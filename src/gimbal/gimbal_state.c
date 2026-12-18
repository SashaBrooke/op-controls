#include <stddef.h>

#include "gimbal_state.h"
#include "hardware_configuration.h"

// Default gimbal state values
const bool                           GIMBAL_DEFAULT_SAVED_CONFIG_FLAG       = true; // No new settings to save on setup
const opcomms_intcomm_GimbalMode     GIMBAL_DEFAULT_SAFE_MODE               = opcomms_intcomm_GimbalMode_FREE; // Safety: force free mode on powerup
const float                          GIMBAL_DEFAULT_AXIS_VALUE              = 0.0f; // Axis position/velocity
const uint16_t                       GIMBAL_DEFAULT_MOTOR_PWM               = 0;
const opcomms_intcomm_MotorDirection GIMBAL_DEFAULT_MOTOR_DIR               = opcomms_intcomm_MotorDirection_CW;
const float                          GIMBAL_DEFAULT_AXIS_SETPOINT           = GIMBAL_DEFAULT_UNSET_ROM;
const float                          GIMBAL_DEFAULT_AXIS_SOFT_LIMIT         = GIMBAL_DEFAULT_UNSET_ROM;
const bool                           GIMBAL_DEFAULT_GLOBAL_STREAMING_STATUS = true;
const uint16_t                       GIMBAL_DEFAULT_STREAM_RATE             = 1;    // Hz
const bool                           GIMBAL_DEFAULT_PAN_AXIS_STREAM         = true;
const bool                           GIMBAL_DEFAULT_PAN_PID_STREAM          = false;
const bool                           GIMBAL_DEFAULT_STATUS_STREAM           = true;

/* Initialize runtime gimbal state */
void setup_gimbal_state(gimbal_state_t *state) {
    state->saved_configuration   = GIMBAL_DEFAULT_SAVED_CONFIG_FLAG;
    state->gimbal_mode           = GIMBAL_DEFAULT_SAFE_MODE;
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        state->axes[i] = (gimbal_axis_state_t){
            .position          = GIMBAL_DEFAULT_AXIS_VALUE,
            .position_setpoint = GIMBAL_DEFAULT_AXIS_SETPOINT,
            .motor_pwm         = GIMBAL_DEFAULT_MOTOR_PWM,
            .motor_dir         = GIMBAL_DEFAULT_MOTOR_DIR,
            .lower_limit       = GIMBAL_DEFAULT_AXIS_SOFT_LIMIT,
            .upper_limit       = GIMBAL_DEFAULT_AXIS_SOFT_LIMIT,
            .lower_hw_limit    = GIMBAL_DEFAULT_AXIS_SOFT_LIMIT,
            .upper_hw_limit    = GIMBAL_DEFAULT_AXIS_SOFT_LIMIT,
            .homing_phase      = opcomms_intcomm_HomingPhase_IDLE,
        };
    }
    state->homing_seq            = 0;
    state->params_version        = 0;
    state->streaming             = GIMBAL_DEFAULT_GLOBAL_STREAMING_STATUS;
    state->stream_rate           = GIMBAL_DEFAULT_STREAM_RATE;
    state->pan_axis_stream       = GIMBAL_DEFAULT_PAN_AXIS_STREAM;
    state->pan_pid_stream        = GIMBAL_DEFAULT_PAN_PID_STREAM;
    state->tilt_axis_stream      = GIMBAL_DEFAULT_PAN_AXIS_STREAM;
    state->tilt_pid_stream       = GIMBAL_DEFAULT_PAN_PID_STREAM;
    state->status_stream         = GIMBAL_DEFAULT_STATUS_STREAM;
}

void gimbal_axis_set_setpoint(gimbal_axis_state_t *ax, float setpoint_raw, float velocity_raw) {
    ax->position_setpoint = setpoint_raw;
    ax->setpoint_velocity = velocity_raw;
    ax->setpoint_seq++;
}

bool gimbal_axis_present(opcomms_intcomm_Axis axis) {
#if !TILT_AXIS_PRESENT
    if (axis == opcomms_intcomm_Axis_TILT) {
        return false;
    }
#endif
    return axis < _opcomms_intcomm_Axis_ARRAYSIZE;
}

/* Check every present axis has soft limits */
bool gimbal_state_limits_set(const gimbal_state_t *state) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        const gimbal_axis_state_t *ax = &state->axes[i];
        if (gimbal_axis_present((opcomms_intcomm_Axis)i) && (ax->lower_limit == GIMBAL_DEFAULT_UNSET_ROM ||
                            ax->upper_limit == GIMBAL_DEFAULT_UNSET_ROM)) {
            return false;
        }
    }
    return true;
}
