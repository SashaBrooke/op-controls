#ifndef GIMBAL_STATE_H
#define GIMBAL_STATE_H

#include <stdint.h>
#include <stdbool.h>
#include "intcomm.pb.h"
#include "controls/pid.h"
#include "controls/motion_params.h"

// Gimbal range of motion (ROM)
#define GIMBAL_DEFAULT_UNSET_ROM  (-1)
#define GIMBAL_360_ROM            (-2)

// Streaming rate bounds (in Hz)
#define GIMBAL_MIN_STREAM_RATE_HZ  1
#define GIMBAL_MAX_STREAM_RATE_HZ  200

/**
 * @struct gimbal_axis_state_t
 * @brief Runtime state of one axis (raw encoder units).
 */
typedef struct {
    float position;
    float position_setpoint;
    float setpoint_velocity;  // Target velocity (raw units / sec), 0 = stationary
    uint32_t setpoint_seq;    // Bumped with each new setpoint (gimbal_axis_set_setpoint)

    // TODO: velocity control
    // float velocity;
    // float velocity_setpoint;

    uint16_t motor_pwm;
    opcomms_intcomm_MotorDirection motor_dir;

    // Soft limits, where moves are allowed. Set by homing
    float lower_limit;
    float upper_limit;

    // Hardware limits, where the limit switches trip. Set by homing
    float lower_hw_limit;
    float upper_hw_limit;

    // Homing progress, as last reported by the control task
    opcomms_intcomm_HomingPhase homing_phase;

    // Active PID parameters and motion limits
    pid_params_t pid_params;
    motion_params_t motion_params;
} gimbal_axis_state_t;

/**
 * @struct gimbal_state_t
 * @brief Represents the runtime state of the gimbal.
 */
typedef struct {
    // Saved flag
    bool saved_configuration;

    // Operational mode
    opcomms_intcomm_GimbalMode gimbal_mode;

    // Per axis, indexed by opcomms_intcomm_Axis
    gimbal_axis_state_t axes[_opcomms_intcomm_Axis_ARRAYSIZE];

    uint32_t homing_seq; // Bumped by each GIMBAL_HOME, so the control task starts a new run

    uint32_t params_version;  // Bumped when any axis's PID params change

    // Global stream
    bool streaming;
    uint16_t stream_rate;

    // Individual stream toggles
    bool pan_axis_stream;
    bool pan_pid_stream;
    bool tilt_axis_stream;
    bool tilt_pid_stream;
    bool status_stream;

} gimbal_state_t;

/**
 * @brief Initializes the runtime gimbal state to safe defaults.
 *
 * @param state Pointer to the gimbal state structure to initialize.
 */
void setup_gimbal_state(gimbal_state_t *state);

/**
 * @brief `true` if the axis is fitted: homed, armed, driven and reported.
 *        An axis that is not stays FREE and needs no limits to arm.
 */
bool gimbal_axis_present(opcomms_intcomm_Axis axis);

/**
 * @brief Sets a new target. Always use this, so the control task sees it as
 *        new and moves it on at `velocity` from now.
 */
void gimbal_axis_set_setpoint(gimbal_axis_state_t *ax, float setpoint_raw, float velocity_raw);

/** @brief `true` if every present axis has both soft limits set. */
bool gimbal_state_limits_set(const gimbal_state_t *state);

#endif // GIMBAL_STATE_H
