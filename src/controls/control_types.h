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
    uint32_t                       homing_seq; /**< A new value starts a homing run */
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
} axis_control_output_t;

typedef struct {
    axis_control_input_t axes[_opcomms_intcomm_Axis_ARRAYSIZE];
} control_input_t;

typedef struct {
    axis_control_output_t axes[_opcomms_intcomm_Axis_ARRAYSIZE];
} control_output_t;

/** Where homing found the limits, in raw units. All GIMBAL_360_ROM if continuous */
typedef struct {
    bool                           continuous;
    float                          hw_lower_raw;
    float                          hw_upper_raw;
    float                          sw_lower_raw;
    float                          sw_upper_raw;
    float                          final_raw;  /**< Where the axis settled */
} homing_result_t;

/**
 * Sent by the control task whenever an axis changes homing phase. `result` is
 * only valid when `phase` is DONE.
 */
typedef struct {
    opcomms_intcomm_Axis           axis;
    uint32_t                       seq;        /**< The run's `homing_seq` */
    opcomms_intcomm_HomingPhase    phase;
    homing_result_t                result;
} homing_event_t;

#endif // CONTROL_TYPES_H
