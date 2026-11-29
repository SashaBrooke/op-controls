#ifndef GIMBAL_STATE_H
#define GIMBAL_STATE_H

#include <stdint.h>
#include <stdbool.h>
#include "controls/pid.h"

// Gimbal range of motion (ROM)
#define GIMBAL_DEFAULT_UNSET_ROM  (-1)
#define GIMBAL_360_ROM            (-2)

// Streaming rate bounds (in Hz)
#define GIMBAL_MIN_STREAM_RATE_HZ  1
#define GIMBAL_MAX_STREAM_RATE_HZ  200

/**
 * @enum gimbal_mode_e
 * @brief Operational modes for the gimbal.
 */
typedef enum {
    GIMBAL_MODE_LOWER_LIMIT,
    GIMBAL_MODE_FREE,
    GIMBAL_MODE_ARMED,
    GIMBAL_MODE_UPPER_LIMIT
} gimbal_mode_e;

/**
 * @struct gimbal_state_t
 * @brief Represents the runtime state of the gimbal.
 */
typedef struct {
    // Saved flag
    bool saved_configuration;

    // Operational mode
    gimbal_mode_e gimbal_mode;

    // Axis information (raw encoder units)
    float pan_position;
    float pan_position_setpoint;

    // TODO: velocity control
    // float pan_velocity;
    // float pan_velocity_setpoint;

    // Axis motor information
    uint16_t pan_motor_pwm;
    uint8_t pan_motor_dir;

    // Axis soft limits (raw encoder units)
    float pan_lower_limit; // TODO: limit_t struct
    float pan_upper_limit;

    // Active PID parameters
    pid_params_t pan_pid_params;
    uint32_t params_version;

    // Global stream
    bool streaming;
    uint16_t stream_rate;

    // Individual stream toggles
    bool pan_pos_stream;
    bool pan_pid_stream;
    bool pan_motor_stream;

} gimbal_state_t;

/**
 * @brief Initializes the runtime gimbal state to safe defaults.
 *
 * @param state Pointer to the gimbal state structure to initialize.
 */
void setup_gimbal_state(gimbal_state_t *state);

#endif // GIMBAL_STATE_H
