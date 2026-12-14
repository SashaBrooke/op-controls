#include "gimbal_state.h"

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

/* Initialize runtime gimbal state */
void setup_gimbal_state(gimbal_state_t *state) {
    state->saved_configuration   = GIMBAL_DEFAULT_SAVED_CONFIG_FLAG;
    state->gimbal_mode           = GIMBAL_DEFAULT_SAFE_MODE;
    state->pan_position          = GIMBAL_DEFAULT_AXIS_VALUE;
    state->pan_position_setpoint = GIMBAL_DEFAULT_AXIS_SETPOINT;
    state->pan_motor_pwm         = GIMBAL_DEFAULT_MOTOR_PWM;
    state->pan_motor_dir         = GIMBAL_DEFAULT_MOTOR_DIR;
    state->pan_lower_limit       = GIMBAL_DEFAULT_AXIS_SOFT_LIMIT;
    state->pan_upper_limit       = GIMBAL_DEFAULT_AXIS_SOFT_LIMIT;
    state->params_version        = 0;
    state->streaming             = GIMBAL_DEFAULT_GLOBAL_STREAMING_STATUS;
    state->stream_rate           = GIMBAL_DEFAULT_STREAM_RATE;
    state->pan_axis_stream       = GIMBAL_DEFAULT_PAN_AXIS_STREAM;
    state->pan_pid_stream        = GIMBAL_DEFAULT_PAN_PID_STREAM;
}
