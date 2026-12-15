#include <zephyr/kernel.h>

#include <geometry_msgs/msg/pose_stamped.h>
#include <geometry_msgs/msg/twist.h>
#include <micro_ros_utilities/string_utilities.h>
#include <microros_transports.h>
#include <rcl/init_options.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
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

static atomic_t estop_active = ATOMIC_INIT(0);

static int chunk_id = 0;
static uint8_t version[3] = { 0, 0, 0 };

enum states state;

/*
 * micro-ROS is not thread-safe: only micro_ros_spin_thread may call rcl/rmw.
 * Producer threads (LiDAR, odometry UART) only store their latest data here,
 * and the spin thread publishes it.
 */
K_MUTEX_DEFINE(pending_mutex);

static struct {
    float ranges[NB_POINTS];
    float intensities[NB_POINTS];
    double start_angle;
    double end_angle;
    int64_t uptime_ms;
    bool ready;
} pending_scan;

static struct {
    float x;
    float y;
    float theta;
    int64_t uptime_ms;
    bool ready;
} pending_odom;

static void set_stamp(builtin_interfaces__msg__Time *stamp, int64_t uptime_ms)
{
    uint64_t epoch_ms = ros_timestamp + uptime_ms;

    stamp->sec = (int32_t)(epoch_ms / 1000);
    stamp->nanosec = (uint32_t)(epoch_ms % 1000) * 1000000;
}

void subscription_callback(const void *msgin)
{
    const geometry_msgs__msg__Twist *uros_msg = (const geometry_msgs__msg__Twist *)msgin;

    if (atomic_get(&estop_active)) {
        return;
    }

    send_command(uros_msg->linear.x,
            uros_msg->linear.y,
            uros_msg->linear.z,
            uros_msg->angular.x,
            uros_msg->angular.y,
            uros_msg->angular.z);
}

/* Called from scan_thread: store data only, no micro-ROS call */
void lidar_scan_callback(const float *range_to_send,
        const float *intensity_to_send,
        const double start_angle,
        const double end_angle)
{
    k_mutex_lock(&pending_mutex, K_FOREVER);
    memcpy(pending_scan.ranges, range_to_send, sizeof(pending_scan.ranges));
    memcpy(pending_scan.intensities, intensity_to_send, sizeof(pending_scan.intensities));
    pending_scan.start_angle = start_angle;
    pending_scan.end_angle = end_angle;
    pending_scan.uptime_ms = k_uptime_get();
    pending_scan.ready = true;
    k_mutex_unlock(&pending_mutex);
}

/* Called from uart_rx_thread: store data only, no micro-ROS call */
void send_odometry_callback(float x, float y, float theta)
{
    k_mutex_lock(&pending_mutex, K_FOREVER);
    pending_odom.x = x;
    pending_odom.y = y;
    pending_odom.theta = theta;
    pending_odom.uptime_ms = k_uptime_get();
    pending_odom.ready = true;
    k_mutex_unlock(&pending_mutex);
}

static void clear_pending_data(void)
{
    k_mutex_lock(&pending_mutex, K_FOREVER);
    pending_scan.ready = false;
    pending_odom.ready = false;
    k_mutex_unlock(&pending_mutex);
}

static void publish_scan(void)
{
    static sensor_msgs__msg__LaserScan scan;
    static float ranges[NB_POINTS];
    static float intensities[NB_POINTS];
    double start_angle, end_angle;
    int64_t uptime_ms;

    k_mutex_lock(&pending_mutex, K_FOREVER);
    if (!pending_scan.ready) {
        k_mutex_unlock(&pending_mutex);
        return;
    }
    memcpy(ranges, pending_scan.ranges, sizeof(ranges));
    memcpy(intensities, pending_scan.intensities, sizeof(intensities));
    start_angle = pending_scan.start_angle;
    end_angle = pending_scan.end_angle;
    uptime_ms = pending_scan.uptime_ms;
    pending_scan.ready = false;
    k_mutex_unlock(&pending_mutex);

    char frame_id[75];
    snprintf(frame_id, sizeof(frame_id), "%s/lds_01_link", namespace);
    scan.header.frame_id.data = frame_id;
    scan.header.frame_id.size = strlen(frame_id);
    scan.header.frame_id.capacity = sizeof(frame_id);
    set_stamp(&scan.header.stamp, uptime_ms);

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

    scan.ranges.data = ranges;
    scan.ranges.size = NB_POINTS;
    scan.ranges.capacity = NB_POINTS;
    scan.intensities.data = intensities;
    scan.intensities.size = NB_POINTS;
    scan.intensities.capacity = NB_POINTS;

    if (rcl_publish(&scan_publisher, &scan, NULL) != RCL_RET_OK) {
        LOG_ERR("Failed to publish message");
    }
}

static void publish_odometry(void)
{
    static geometry_msgs__msg__PoseStamped pose_stamped_msg;
    float x, y, theta;
    int64_t uptime_ms;

    k_mutex_lock(&pending_mutex, K_FOREVER);
    if (!pending_odom.ready) {
        k_mutex_unlock(&pending_mutex);
        return;
    }
    x = pending_odom.x;
    y = pending_odom.y;
    theta = pending_odom.theta;
    uptime_ms = pending_odom.uptime_ms;
    pending_odom.ready = false;
    k_mutex_unlock(&pending_mutex);

    char frame_id[60];
    snprintf(frame_id, sizeof(frame_id), "%s/odom", namespace);
    pose_stamped_msg.header.frame_id.data = frame_id;
    pose_stamped_msg.header.frame_id.size = strlen(frame_id);
    pose_stamped_msg.header.frame_id.capacity = sizeof(frame_id);
    set_stamp(&pose_stamped_msg.header.stamp, uptime_ms);

    pose_stamped_msg.pose.position.x = x;
    pose_stamped_msg.pose.position.y = y;
    pose_stamped_msg.pose.position.z = 0;

    // Yaw-only rotation to quaternion
    pose_stamped_msg.pose.orientation.w = cos((double)theta * 0.5);
    pose_stamped_msg.pose.orientation.x = 0;
    pose_stamped_msg.pose.orientation.y = 0;
    pose_stamped_msg.pose.orientation.z = sin((double)theta * 0.5);

    if (rcl_publish(&odom_publisher, &pose_stamped_msg, NULL) != RCL_RET_OK) {
        LOG_ERR("Failed to publish odometry message");
    }
}

void init_odometry_publisher(rcl_node_t *node)
{
    char odom_topic_name[60];

    snprintf(odom_topic_name, sizeof(odom_topic_name), "/%s/odom_raw", namespace);
    rclc_publisher_init_best_effort(&odom_publisher,
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, PoseStamped),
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
    init_cmd_vel_subscriber(&node);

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
    atomic_set(&estop_active, 1);
    LOG_INF("cmd_vel disabled");
}

void enable_cmd_vel(void)
{
    atomic_set(&estop_active, 0);
    LOG_INF("cmd_vel enabled");
}

#define AGENT_PING_PERIOD_MS 1000

void spin_micro_ros_node(void)
{
    int64_t last_ping = 0;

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

                    clear_pending_data();
                    last_ping = k_uptime_get();
                    state = CONNECTED;
                } else {
                    LOG_ERR("Failed to initialize micro-ROS node");
                    state = DISCONNECTED;
                }
                break;
            case CONNECTED:
                if (k_uptime_get() - last_ping >= AGENT_PING_PERIOD_MS) {
                    last_ping = k_uptime_get();
                    if (rmw_uros_ping_agent(100, 10) != RMW_RET_OK) {
                        state = DISCONNECTED;
                        break;
                    }
                }
                publish_odometry();
                publish_scan();
                rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
                // Short sleep so lower-priority producer threads can always run
                k_msleep(5);
                continue;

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
