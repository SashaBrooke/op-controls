#ifndef CONTROL_TYPES_H
#define CONTROL_TYPES_H

#include <stdint.h>
#include <stdbool.h>

#include "intcomm.pb.h"
#include "gimbal/gimbal_state.h"
#include "controls/pid.h"

typedef struct {
    float                          max_vel;   /**< Max profile velocity (raw units / sec) */
    float                          max_accel; /**< Max profile acceleration/deceleration (raw units / sec^2) */
} motion_params_t;

typedef struct {
    opcomms_intcomm_GimbalMode     mode;
    float                          setpoint_raw;
    float                          lower_limit_raw;
    float                          upper_limit_raw;
    pid_params_t                   pid_params;
    motion_params_t                motion_params;
    uint32_t                       params_version;
} axis_control_input_t;

typedef struct {
    float                          measured_raw;
    float                          setpoint_raw;
    uint16_t                       motor_pwm;
    opcomms_intcomm_MotorDirection motor_dir;
    float                          p_term;
    float                          i_term;
    float                          d_term;
    float                          pid_output;
    opcomms_intcomm_HomingPhase    homing_phase;
} axis_control_output_t;

typedef struct {
    axis_control_input_t axes[_opcomms_intcomm_Axis_ARRAYSIZE];
} control_input_t;

typedef struct {
    axis_control_output_t axes[_opcomms_intcomm_Axis_ARRAYSIZE];
} control_output_t;

#endif // CONTROL_TYPES_H
