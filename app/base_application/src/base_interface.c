#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "pb_decode.h"
#include "pb_encode.h"

#include "base_interface.h"
#include "src/minipock.pb.h"

LOG_MODULE_REGISTER(base_interface, LOG_LEVEL_INF);

static struct base_interface_trigger *base_interface_trigger;

// Save timestamp of last message
static uint64_t last_msg_timestamp;

// UART
static const struct device *const uart_dev = DEVICE_DT_GET(DT_ALIAS(rbdc_serial_port));

// RX UART buffer for odom message
static char rx_buf[odom_size];
static int rx_buf_pos;

K_MSGQ_DEFINE(uart_msgq, odom_size, 10, 4);

// The motor board ends a frame after 5 ms of silence on the line
#define COMMAND_FRAME_GAP_MS 10

// Protects the UART transmission and the command state below
static K_MUTEX_DEFINE(command_mutex);
static int64_t last_command_uptime;
static int64_t last_command_end;
static bool command_active;
static bool estop_latched;

void process_odometry_msg()
{
    static char data[odom_size];

    while (k_msgq_get(&uart_msgq, &data, K_FOREVER) == 0) {

        pb_istream_t stream = pb_istream_from_buffer(data, odom_size);

        odom msg = odom_init_zero;

        if (!pb_decode(&stream, odom_fields, &msg)) {
            continue;
        }

        if (base_interface_trigger->odometry_callback != NULL) {
            base_interface_trigger->odometry_callback((float)msg.x, (float)msg.y, (float)msg.theta);
        }
    }
}

void uart_callback_handler(const struct device *dev, void *user_data)
{
    while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {

        if (k_uptime_get() - last_msg_timestamp > 5) {
            if (rx_buf_pos == odom_size) {
                k_msgq_put(&uart_msgq, rx_buf, K_NO_WAIT);
            }
            rx_buf_pos = 0;
        }

        if (uart_irq_rx_ready(dev)) {
            int length = uart_fifo_read(dev, &rx_buf[rx_buf_pos], 1);
            rx_buf_pos += length;
            last_msg_timestamp = k_uptime_get();
        }
    }
}

// Writes one command frame. command_mutex must be held.
static void write_command(const cmd_vel *msg)
{
    uint8_t buffer[cmd_vel_size];

    pb_ostream_t stream = pb_ostream_from_buffer(buffer, sizeof(buffer));

    if (!pb_encode(&stream, cmd_vel_fields, msg)) {
        return;
    }

    // If the length is still 0, manually add a dummy field
    if (stream.bytes_written == 0) {
        buffer[0] = 0x00; // Add a dummy byte
        stream.bytes_written = 1;
    }

    // Keep the line idle between frames, or the motor board merges them
    int64_t gap_ms = last_command_end + COMMAND_FRAME_GAP_MS - k_uptime_get();
    if (gap_ms > 0) {
        k_msleep(gap_ms);
    }

    for (int i = 0; i < stream.bytes_written; i++) {
        uart_poll_out(uart_dev, buffer[i]);
    }

    last_command_end = k_uptime_get();
}

// Sends a null command. command_mutex must be held.
static void write_stop(void)
{
    static const cmd_vel stop_msg = cmd_vel_init_zero;

    command_active = false;
    write_command(&stop_msg);
}

void send_command(float linear_x,
        float linear_y,
        float linear_z,
        float angular_x,
        float angular_y,
        float angular_z)
{
    cmd_vel msg = cmd_vel_init_zero;
    msg.linear_x = linear_x;
    msg.linear_y = linear_y;
    msg.linear_z = linear_z;
    msg.angular_x = angular_x;
    msg.angular_y = angular_y;
    msg.angular_z = angular_z;

    k_mutex_lock(&command_mutex, K_FOREVER);
    if (!estop_latched) {
        last_command_uptime = k_uptime_get();
        command_active = true;
        write_command(&msg);
    }
    k_mutex_unlock(&command_mutex);
}

void base_interface_stop(void)
{
    k_mutex_lock(&command_mutex, K_FOREVER);
    write_stop();
    k_mutex_unlock(&command_mutex);
}

void base_interface_set_estop(bool active)
{
    k_mutex_lock(&command_mutex, K_FOREVER);
    estop_latched = active;
    // Also on release: the robot only moves again on a new command
    write_stop();
    k_mutex_unlock(&command_mutex);
}

// Independent from the micro-ROS thread, which can block when the link is lost
static void command_watchdog(void)
{
    if (!device_is_ready(uart_dev)) {
        LOG_ERR("UART device not found!");
        return;
    }

    while (1) {
        int64_t wait_ms = CONFIG_CMD_VEL_STOP_PERIOD_MS;

        k_mutex_lock(&command_mutex, K_FOREVER);
        int64_t remaining_ms = last_command_uptime + CONFIG_CMD_VEL_TIMEOUT_MS - k_uptime_get();

        if (command_active && remaining_ms > 0) {
            wait_ms = MIN(wait_ms, remaining_ms);
        } else {
            if (command_active) {
                LOG_WRN("No cmd_vel for %d ms, stopping", CONFIG_CMD_VEL_TIMEOUT_MS);
            }
            write_stop();
        }
        k_mutex_unlock(&command_mutex);

        k_msleep(wait_ms);
    }
}

int init_base_interface(struct base_interface_trigger *trigger)
{
    int ret;

    base_interface_trigger = trigger;

    // Init UART
    if (!device_is_ready(uart_dev)) {
        LOG_ERR("UART device not found!");
        return -ENODEV;
    }

    ret = uart_irq_callback_set(uart_dev, uart_callback_handler);

    if (ret < 0) {
        if (ret == -ENOTSUP) {
            LOG_ERR("Interrupt-driven UART API support not enabled");
        } else if (ret == -ENOSYS) {
            LOG_ERR("UART device does not support interrupt-driven API");
        } else {
            LOG_ERR("Error setting UART callback: %d", ret);
        }
        return ret;
    }

    // Enable UART RX interrupt
    uart_irq_rx_enable(uart_dev);
    uart_irq_tx_disable(uart_dev);

    return 0;
}

K_THREAD_DEFINE(uart_rx_thread, 1024, process_odometry_msg, NULL, NULL, NULL, 5, 0, 0);
// Higher priority than the micro-ROS thread
K_THREAD_DEFINE(command_watchdog_thread, 1024, command_watchdog, NULL, NULL, NULL, 1, 0, 0);
