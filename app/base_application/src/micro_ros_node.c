#include <zephyr/kernel.h>

#include <geometry_msgs/msg/twist.h>
#include <micro_ros_utilities/string_utilities.h>
#include <microros_transports.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/init_options.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>

#include <minipock_msgs/srv/get_chunk.h>
#include <minipock_msgs/srv/trig_update.h>
#include <type_utilities.h>

#include "base_interface.h"
#include "flash_storage.h"
#include "math_constants.h"
#include "micro_ros_node.h"
#include "scan.h"
#include "update.h"

LOG_MODULE_REGISTER(micro_ros_node, LOG_LEVEL_DBG);

#define UPDATE_CHUNK_SIZE 1024

static rclc_executor_t executor;
static rcl_publisher_t odom_publisher;
static rcl_publisher_t scan_publisher;
static rcl_subscription_t cmd_vel_subscriber;
static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rcl_init_options_t init_options;
static rcl_client_t client;
static rcl_client_t client_update;

static char namespace[50];

static struct base_interface_trigger base_callback;
static struct scan_trigger scan_callback;

minipock_msgs__srv__TrigUpdate_Request req;
minipock_msgs__srv__TrigUpdate_Response res;

minipock_msgs__srv__GetChunk_Request req_chunk;
minipock_msgs__srv__GetChunk_Response res_chunk;

static geometry_msgs__msg__Twist cmd_vel_twist_msg;
static uint64_t ros_timestamp;

bool iniatialized = true;

static bool estop_active = false;

static int chunk_id = 0;
static uint8_t version[3] = { 0, 0, 0 };

enum states state;

void subscription_callback(const void *msgin)
{
    const geometry_msgs__msg__Twist *uros_msg = (const geometry_msgs__msg__Twist *)msgin;

    send_command(uros_msg->linear.x,
            uros_msg->linear.y,
            uros_msg->linear.z,
            uros_msg->angular.x,
            uros_msg->angular.y,
            uros_msg->angular.z);
}

void lidar_scan_callback(const float *range_to_send,
        const float *intensity_to_send,
        const double start_angle,
        const double end_angle)
{
    static sensor_msgs__msg__LaserScan scan;

    char frame_id[75];
    snprintf(frame_id, sizeof(frame_id), "%s/lds_01_link", namespace);
    scan.header.frame_id.data = frame_id;
    scan.header.frame_id.size = strlen(frame_id);
    scan.header.frame_id.capacity = sizeof(frame_id);
    scan.header.stamp.sec = (int32_t)((ros_timestamp + k_uptime_get()) / 1000);
    scan.header.stamp.nanosec = (uint32_t)((ros_timestamp + k_uptime_get()) % 1000) * 1000000;

    double span = end_angle - start_angle;
    if (span < 0) {
        span += 2.0 * M_PI;
    }

    scan.angle_min = start_angle;
    scan.angle_increment = span / (double)(NB_POINTS - 1);
    scan.angle_max = start_angle + span;
    scan.time_increment = 0;
    scan.scan_time = 0.1;
    scan.range_min = 0.02;
    scan.range_max = 12;

    scan.ranges.data = (float *)range_to_send;
    scan.ranges.size = NB_POINTS;
    scan.ranges.capacity = NB_POINTS;
    scan.intensities.data = (float *)intensity_to_send;
    scan.intensities.size = NB_POINTS;
    scan.intensities.capacity = NB_POINTS;

    if (state == CONNECTED) {
        if (rcl_publish(&scan_publisher, &scan, NULL) != RCL_RET_OK) {
            LOG_ERR("Failed to publish message");
        }
    }
}

/*
 * Fixed diagonal covariances of the odometry, row-major 6x6 over (x, y, z, rot_x, rot_y, rot_z).
 * The robot is planar: z, roll and pitch are not estimated and get a large variance so that
 * consumers (robot_localization, Nav2) ignore them. A zero matrix would claim perfect certainty.
 * Units: m^2, rad^2 for the pose; (m/s)^2, (rad/s)^2 for the twist.
 */
#define ODOM_POSE_COV_XY 1e-3
#define ODOM_POSE_COV_YAW 1e-2
#define ODOM_TWIST_COV_LINEAR 1e-3
#define ODOM_TWIST_COV_YAW 1e-2
#define ODOM_COV_UNUSED 1e6

static void fill_diagonal_covariance(double cov[36], double xy, double yaw)
{
    const double diagonal[6] = { xy, xy, ODOM_COV_UNUSED, ODOM_COV_UNUSED, ODOM_COV_UNUSED, yaw };

    memset(cov, 0, 36 * sizeof(double));
    for (int i = 0; i < 6; i++) {
        cov[i * 6 + i] = diagonal[i];
    }
}

/* Wrap an angle difference to [-pi, pi] so that crossing +/-pi gives the shortest rotation. */
static double wrap_angle(double angle)
{
    while (angle > M_PI) {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI) {
        angle += 2.0 * M_PI;
    }
    return angle;
}

void send_odometry_callback(float x, float y, float theta)
{
    static nav_msgs__msg__Odometry odom_msg;
    static char frame_id[60];
    static char child_frame_id[70];
    static bool msg_initialized;

    /* Previous pose and its local timestamp, used to derive the velocity */
    static bool has_previous;
    static double prev_x, prev_y, prev_theta;
    static int64_t prev_time_ns;

    /* Local monotonic time of reception, in tick resolution (finer than k_uptime_get()) */
    const int64_t now_ns = (int64_t)k_ticks_to_ns_floor64(k_uptime_ticks());

    if (!msg_initialized) {
        fill_diagonal_covariance(odom_msg.pose.covariance, ODOM_POSE_COV_XY, ODOM_POSE_COV_YAW);
        fill_diagonal_covariance(
                odom_msg.twist.covariance, ODOM_TWIST_COV_LINEAR, ODOM_TWIST_COV_YAW);
        msg_initialized = true;
    }

    /* Twist in the robot frame, from the difference between two successive poses */
    double vx = 0.0, vy = 0.0, wz = 0.0;

    if (has_previous && now_ns > prev_time_ns) {
        const double dt = (double)(now_ns - prev_time_ns) * 1e-9;
        const double dx = (double)x - prev_x;
        const double dy = (double)y - prev_y;
        const double dtheta = wrap_angle((double)theta - prev_theta);

        /* Rotate the world-frame displacement into the robot frame at mid-step heading */
        const double heading = prev_theta + 0.5 * dtheta;
        const double c = cos(heading);
        const double s = sin(heading);

        vx = (c * dx + s * dy) / dt;
        vy = (-s * dx + c * dy) / dt;
        wz = dtheta / dt;
    }

    prev_x = x;
    prev_y = y;
    prev_theta = theta;
    prev_time_ns = now_ns;
    has_previous = true;

    /* Header and frames (namespace may change after a reconnection) */
    snprintf(frame_id, sizeof(frame_id), "%s/odom", namespace);
    odom_msg.header.frame_id.data = frame_id;
    odom_msg.header.frame_id.size = strlen(frame_id);
    odom_msg.header.frame_id.capacity = sizeof(frame_id);

    snprintf(child_frame_id, sizeof(child_frame_id), "%s/base_footprint", namespace);
    odom_msg.child_frame_id.data = child_frame_id;
    odom_msg.child_frame_id.size = strlen(child_frame_id);
    odom_msg.child_frame_id.capacity = sizeof(child_frame_id);

    const int64_t stamp_ns = (int64_t)ros_timestamp * 1000000LL + now_ns;
    odom_msg.header.stamp.sec = (int32_t)(stamp_ns / 1000000000LL);
    odom_msg.header.stamp.nanosec = (uint32_t)(stamp_ns % 1000000000LL);

    /* Pose: planar, yaw-only quaternion */
    odom_msg.pose.pose.position.x = x;
    odom_msg.pose.pose.position.y = y;
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation.x = 0.0;
    odom_msg.pose.pose.orientation.y = 0.0;
    odom_msg.pose.pose.orientation.z = sin((double)theta * 0.5);
    odom_msg.pose.pose.orientation.w = cos((double)theta * 0.5);

    odom_msg.twist.twist.linear.x = vx;
    odom_msg.twist.twist.linear.y = vy;
    odom_msg.twist.twist.linear.z = 0.0;
    odom_msg.twist.twist.angular.x = 0.0;
    odom_msg.twist.twist.angular.y = 0.0;
    odom_msg.twist.twist.angular.z = wz;

    if (state == CONNECTED) {
        if (rcl_publish(&odom_publisher, &odom_msg, NULL) != RCL_RET_OK) {
            LOG_ERR("Failed to publish odometry message");
        }
    }
}

void init_odometry_publisher(rcl_node_t *node)
{
    char odom_topic_name[60];

    snprintf(odom_topic_name, sizeof(odom_topic_name), "/%s/odom_raw", namespace);
    rclc_publisher_init_best_effort(&odom_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
            odom_topic_name);
}

void init_scan_publisher(rcl_node_t *node)
{
    char scan_topic_name[60];
    snprintf(scan_topic_name, sizeof(scan_topic_name), "/%s/scan_raw", namespace);
    static rmw_qos_profile_t custom_qos_profile = rmw_qos_profile_sensor_data;

    rclc_publisher_init(&scan_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
            scan_topic_name,
            &custom_qos_profile);
}

void init_cmd_vel_subscriber(rcl_node_t *node)
{
    char cmd_vel_topic_name[60];
    snprintf(cmd_vel_topic_name, sizeof(cmd_vel_topic_name), "/%s/cmd_vel", namespace);
    rclc_subscription_init_best_effort(&cmd_vel_subscriber,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            cmd_vel_topic_name);
}

void update_chunk_received(const void *msgin)
{
    const minipock_msgs__srv__GetChunk_Response *in
            = (const minipock_msgs__srv__GetChunk_Response *)msgin;

    LOG_DBG("Chunk received: %lld", in->chunk_id);
    LOG_DBG("Chunk Success: %d", in->success);
    LOG_DBG("Chunk Checksum: %lld", in->chunk_checksum);

    if (in->success == 0) {
        LOG_DBG("Message received %lld, size: %d", in->chunk_id, in->chunk_byte.size);

        uint8_t crc = 0;
        crc = crc8_ccitt(crc, in->chunk_byte.data, in->chunk_byte.size);

        LOG_DBG("CRC: %d", crc);
        if (crc == in->chunk_checksum) {
            LOG_DBG("Checksum OK");
            update_write_chunk(in->chunk_id, in->chunk_byte.data, in->chunk_byte.size);
        } else {
            LOG_ERR("Checksum failed");
        }

        minipock_msgs__srv__GetChunk_Request__init(&req_chunk);

        req_chunk.version.major = version[0];
        req_chunk.version.minor = version[1];
        req_chunk.version.patch = version[2];

        req_chunk.chunk_id = in->chunk_id + 1;
        req_chunk.chunk_size = UPDATE_CHUNK_SIZE;

        int64_t seq;

        int ret = rcl_send_request(&client_update, &req_chunk, &seq);

        if (ret != RCL_RET_OK) {
            LOG_ERR("Failed to send request %d", ret);
            return;
        }
    } else if (in->success == 2) {
        LOG_INF("Download Finished");
        boot_request_upgrade((int)BOOT_UPGRADE_PERMANENT);
    }
}

void update_service_callback(const void *msgin)
{
    const minipock_msgs__srv__TrigUpdate_Response *in
            = (const minipock_msgs__srv__TrigUpdate_Response *)msgin;

    if (in->success == 0 && in->new_version_available) {
        LOG_DBG("New version: %d.%d.%d",
                in->new_version.major,
                in->new_version.minor,
                in->new_version.patch);

        minipock_msgs__srv__GetChunk_Request__init(&req_chunk);

        req_chunk.version.major = in->new_version.major;
        req_chunk.version.minor = in->new_version.minor;
        req_chunk.version.patch = in->new_version.patch;

        version[0] = in->new_version.major;
        version[1] = in->new_version.minor;
        version[2] = in->new_version.patch;

        req_chunk.chunk_id = 0;
        req_chunk.chunk_size = UPDATE_CHUNK_SIZE;

        int64_t seq;

        int ret = rcl_send_request(&client_update, &req_chunk, &seq);

        if (ret != RCL_RET_OK) {
            LOG_ERR("Failed to send request %d", ret);
            return;
        }
    }
}

void destroy_micro_ros_node(void)
{
    LOG_INF("Destroying micro-ROS node");

    rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    if (rcl_publisher_fini(&odom_publisher, &node) != RCL_RET_OK) {
        LOG_ERR("Failed to destroy odometry publisher");
    }

    if (rcl_publisher_fini(&scan_publisher, &node) != RCL_RET_OK) {
        LOG_ERR("Failed to destroy scan publisher");
    }

    if (rcl_subscription_fini(&cmd_vel_subscriber, &node) != RCL_RET_OK) {
        LOG_ERR("Failed to destroy cmd_vel subscriber");
    }

    if (rclc_executor_fini(&executor) != RCL_RET_OK) {
        LOG_ERR("Failed to destroy executor");
    }

    if (rcl_node_fini(&node) != RCL_RET_OK) {
        LOG_ERR("Failed to destroy node");
    }

    if (rclc_support_fini(&support) != RCL_RET_OK) {
        LOG_ERR("Failed to destroy support");
    }
}

int init_micro_ros_transport(void)
{
    static zephyr_transport_params_t agent_param
            = { { 0, 0, 0 }, CONFIG_MICROROS_AGENT_IP, CONFIG_MICROROS_AGENT_PORT };

    char ip_address[16];

    flash_storage_read(AGENT_IP, ip_address, sizeof(ip_address));

    if (strlen(ip_address) != 0 && ip_address[0] != 0xFF) {
        memcpy(agent_param.ip, ip_address, strlen(ip_address));
    }

    rmw_uros_set_custom_transport(MICRO_ROS_FRAMING_REQUIRED,
            (void *)&agent_param,
            zephyr_transport_open,
            zephyr_transport_close,
            zephyr_transport_write,
            zephyr_transport_read);

    return 0;
}

int micro_ros_node_get_last_version(void)
{
    int64_t seq;
    int ret = 0;

    minipock_msgs__srv__TrigUpdate_Request__init(&req);

    uint8_t major, minor, revision;
    update_get_current_version(&major, &minor, &revision);

    req.actual_version.major = major;
    req.actual_version.minor = minor;
    req.actual_version.patch = revision;

    k_sleep(K_SECONDS(1));

    ret = rcl_send_request(&client, &req, &seq);
    if (ret != RCL_RET_OK) {
        LOG_ERR("Failed to send request");
    }

    return ret;
}

int init_micro_ros_node(void)
{
    if (iniatialized) {
        init_options = rcl_get_zero_initialized_init_options();
        allocator = rcl_get_default_allocator();

        // Initialize micro-ROS with options
        if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK) {
            LOG_ERR("Failed to initialize init options");
        }

        if (rcl_init_options_set_domain_id(&init_options, CONFIG_ROS_ROS_DOMAIN_ID) != RCL_RET_OK) {
            LOG_ERR("Failed to set domain id");
        }

        flash_storage_read(NAMESPACE, namespace, sizeof(namespace));

        if (strlen(namespace) == 0 || namespace[0] == 0xFF) {
            strcpy(namespace, CONFIG_ROS_NAMESPACE);
            flash_storage_write(NAMESPACE, namespace, strlen(namespace));
        }
    }

    if (rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator)
            != RCL_RET_OK) {
        LOG_ERR("Failed to initialize support");
        return -1;
    }

    // Initialize node
    if (rclc_node_init_default(&node, namespace, "", &support) != RCL_RET_OK) {
        LOG_ERR("Failed to create node");
        return -1;
    }

    // Initialize publishers
    init_odometry_publisher(&node);
    init_scan_publisher(&node);
    if (!estop_active) {
        init_cmd_vel_subscriber(&node);
    }

    // Create client
    char service_name[75];
    snprintf(service_name, sizeof(service_name), "/%s/firmware_update", namespace);
    if (rclc_client_init_default(&client,
                &node,
                ROSIDL_GET_SRV_TYPE_SUPPORT(minipock_msgs, srv, TrigUpdate),
                service_name)
            != RCL_RET_OK) {
        LOG_ERR("Failed to create client");
        return -1;
    }

    snprintf(service_name, sizeof(service_name), "/%s/firmware_update/chunk", namespace);
    if (rclc_client_init_default(&client_update,
                &node,
                ROSIDL_GET_SRV_TYPE_SUPPORT(minipock_msgs, srv, GetChunk),
                service_name)
            != RCL_RET_OK) {
        LOG_ERR("Failed to create client");
        return;
    }

    // Create executor
    executor = rclc_executor_get_zero_initialized_executor();
    if (rclc_executor_init(&executor, &support.context, 3, &allocator)) {
        LOG_ERR("Failed to initialize executor");
        return -1;
    }

    // Add subscribers to executor
    if (rclc_executor_add_subscription(&executor,
                &cmd_vel_subscriber,
                &cmd_vel_twist_msg,
                &subscription_callback,
                ON_NEW_DATA)) {
        LOG_ERR("Failed to add subscription to executor");
        return -1;
    }

    // Add client to executor
    if (rclc_executor_add_client(&executor, &client, &res, update_service_callback) != RCL_RET_OK) {
        LOG_ERR("Failed to add client to executor");
        return -1;
    }

    // Initialize chunk response
    static micro_ros_utilities_memory_conf_t conf = { 0 };

    conf.max_string_capacity = 50;
    conf.max_ros2_type_sequence_capacity = UPDATE_CHUNK_SIZE;
    conf.max_basic_type_sequence_capacity = UPDATE_CHUNK_SIZE;

    bool success = micro_ros_utilities_create_message_memory(
            ROSIDL_GET_MSG_TYPE_SUPPORT(minipock_msgs, srv, GetChunk_Response), &res_chunk, conf);

    if (rclc_executor_add_client(&executor, &client_update, &res_chunk, update_chunk_received)
            != RCL_RET_OK) {
        LOG_ERR("Failed to add client to executor");
        return;
    }

    // Synchronize time
    rmw_uros_sync_session(1000);
    ros_timestamp = rmw_uros_epoch_millis() - k_uptime_get();

    if (iniatialized) {
        // Initialize base interface
        base_callback.odometry_callback = send_odometry_callback;

        init_base_interface(&base_callback);

        // Initialize scan
        scan_callback.lidar_scan_callback = lidar_scan_callback;

        init_scan(&scan_callback);
    }

    iniatialized = false;
    state = WAITING;

    return 0;
}

enum states get_micro_ros_node_status(void)
{
    return state;
}

const char *get_micro_ros_node_status_string(enum states state)
{
    switch (state) {
        case WAITING:
            return "WAITING";
        case AVAILABLE:
            return "AVAILABLE";
        case CONNECTED:
            return "CONNECTED";
        case DISCONNECTED:
            return "DISCONNECTED";
        default:
            return "UNKNOWN";
    }
}

void disable_cmd_vel(void)
{
    estop_active = true;

    if (state != CONNECTED) {
        LOG_WRN("Cannot disable cmd_vel, node is not connected");
        return;
    }

    if (rcl_subscription_fini(&cmd_vel_subscriber, &node) != RCL_RET_OK) {
        LOG_ERR("Failed to disable cmd_vel subscriber");
    } else {
        LOG_INF("cmd_vel subscriber disabled successfully");
    }
}

void enable_cmd_vel(void)
{
    estop_active = false;

    if (state != CONNECTED) {
        LOG_WRN("Cannot enable cmd_vel, node is not connected");
        return;
    }

    init_cmd_vel_subscriber(&node);
}

void spin_micro_ros_node(void)
{
    state = WAITING;

    while (1) {
        switch (state) {
            case WAITING:
                if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
                    LOG_WRN("Agent found");
                    state = AVAILABLE;
                }
                break;
            case AVAILABLE:
                if (init_micro_ros_node() == 0) {
                    LOG_WRN("Micro-ROS node initialized");

                    micro_ros_node_get_last_version();

                    state = CONNECTED;
                } else {
                    LOG_ERR("Failed to initialize micro-ROS node");
                    state = DISCONNECTED;
                }
                break;
            case CONNECTED:
                int ret = rmw_uros_ping_agent(100, 10);
                if (ret != RMW_RET_OK) {
                    state = DISCONNECTED;
                }
                if (state == CONNECTED) {
                    LOG_DBG("Spinning micro-ROS node");
                    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
                }
                break;
            case DISCONNECTED:
                LOG_WRN("Agent disconnected");
                // k_timer_stop(&my_timer);
                destroy_micro_ros_node();
                state = WAITING;
                break;
            default:
                break;
        }
        k_msleep(100);
    }
}

K_THREAD_DEFINE(micro_ros_spin_thread, 8192, spin_micro_ros_node, NULL, NULL, NULL, 3, 0, 0);
