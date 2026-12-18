#ifndef CONTROLLER_MODULE_H
#define CONTROLLER_MODULE_H

#include <stdint.h>
#include <stdbool.h>

#include "gimbal/gimbal.h"
#include "controls/pid.h"
#include "controls/control_types.h"

typedef struct {
    opcomms_intcomm_MotorDirection motor_dir;
    uint16_t motor_pwm;
    float    p_term;
    float    i_term;
    float    d_term;
    float    pid_output;    /**< PID only, before feedforward */
    float    feedforward;   /**< Kv * planned velocity */
    float    total_output;  /**< pid_output + feedforward, clamped: drives the motor */
} controller_actuation_t;

void controller_module_init(gimbal_t *gimbal);

controller_actuation_t controller_module_step(
    opcomms_intcomm_Axis axis,
    gimbal_t *gimbal,
    const axis_control_input_t *cmd,
    float measured_raw,
    float target_raw,
    float velocity_raw,
    bool drive_enabled,
    float dt_sec
);

#endif // CONTROLLER_MODULE_H
