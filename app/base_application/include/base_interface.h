#ifndef MOTOR_INTERFACE_H
#define MOTOR_INTERFACE_H

#include <stdbool.h>

struct base_interface_trigger {
    void (*odometry_callback)(float x, float y, float theta);
};

void send_command(float linear_x,
        float linear_y,
        float linear_z,
        float angular_x,
        float angular_y,
        float angular_z);

// Sends a null command now. The watchdog repeats it until a new command is sent.
void base_interface_stop(void);

// While active, stops the robot and drops every command.
void base_interface_set_estop(bool active);

int init_base_interface(struct base_interface_trigger *trigger);

#endif // MOTOR_INTERFACE_H
