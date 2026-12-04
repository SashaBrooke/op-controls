#ifndef CONTROL_TYPES_H
#define CONTROL_TYPES_H

#include <stdint.h>
#include <stdbool.h>

#include "gimbal/gimbal_state.h"
#include "controls/pid.h"

typedef enum {
    GIMBAL_AXIS_PAN = 0,
    GIMBAL_AXIS_TILT,
    GIMBAL_AXIS_COUNT
} gimbal_axis_e;

typedef enum {
    HOMING_PHASE_IDLE = 0,
    HOMING_PHASE_SEEK_LOWER,
    HOMING_PHASE_SEEK_UPPER,
    HOMING_PHASE_DONE
} homing_phase_e;

typedef struct {
    float max_vel;   /**< Max profile velocity (raw units / sec) */
    float max_accel; /**< Max profile acceleration/deceleration (raw units / sec^2) */
} motion_params_t;

typedef struct {
    gimbal_mode_e   mode;
    float           setpoint_raw;
    float           lower_limit_raw;
    float           upper_limit_raw;
    pid_params_t    pid_params;
    motion_params_t motion_params;
    uint32_t        params_version;
} axis_control_input_t;

typedef struct {
    float          measured_raw;
    float          setpoint_raw;
    uint16_t       motor_pwm;
    uint8_t        motor_dir;
    float          p_term;
    float          i_term;
    float          d_term;
    float          pid_output;
    homing_phase_e homing_phase;
} axis_control_output_t;

typedef struct {
    axis_control_input_t axes[GIMBAL_AXIS_COUNT];
} control_input_t;

typedef struct {
    axis_control_output_t axes[GIMBAL_AXIS_COUNT];
} control_output_t;

#endif // CONTROL_TYPES_H
