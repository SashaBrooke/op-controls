#include <math.h>

#include "pico/stdlib.h"
#include "hardware/pwm.h"

#include "controls/controller_module.h"
#include "hardware_configuration.h"
#include "sensors/axis_encoder.h"

typedef struct {
    pid_controller_t pid;
    uint32_t         applied_params_version;
    bool             initialized;
} controller_axis_state_t;

static controller_axis_state_t s_ctrl_state[_opcomms_intcomm_Axis_ARRAYSIZE] = {0};

static void write_motor_outputs(opcomms_intcomm_Axis axis,
                                opcomms_intcomm_MotorDirection dir,
                                uint16_t pwm) {
    if (axis == opcomms_intcomm_Axis_PAN) {
        gpio_put(PAN_MOTOR_DIR_PIN, dir == opcomms_intcomm_MotorDirection_CCW);  // CCW drives the pin HIGH
        pwm_set_gpio_level(PAN_PWM_PIN, pwm);
    }
#if TILT_AXIS_PRESENT
    if (axis == opcomms_intcomm_Axis_TILT) {
        gpio_put(TILT_MOTOR_DIR_PIN, dir == opcomms_intcomm_MotorDirection_CCW);  // CCW drives the pin HIGH
        pwm_set_gpio_level(TILT_PWM_PIN, pwm);
    }
#endif
}

void controller_module_init(gimbal_t *gimbal) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        pid_params_t params = (gimbal != NULL) ? gimbal->config.pid_params[i] : (pid_params_t){0};
        s_ctrl_state[i] = (controller_axis_state_t){
            .pid = pid_setup(params, axis_counts_per_turn((opcomms_intcomm_Axis)i)),
            .applied_params_version = 0,
            .initialized = true,
        };
    }
}

controller_actuation_t controller_module_step(
    opcomms_intcomm_Axis axis,
    gimbal_t *gimbal,
    const axis_control_input_t *cmd,
    float measured_raw,
    float target_raw,
    float velocity_raw,
    bool drive_enabled,
    float dt_sec
) {
    controller_actuation_t out = {0};
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || cmd == NULL) {
        return out;
    }

    controller_axis_state_t *st = &s_ctrl_state[axis];
    if (!st->initialized) {
        pid_params_t params = (gimbal != NULL) ? gimbal->config.pid_params[axis] : (pid_params_t){0};
        st->pid = pid_setup(params, axis_counts_per_turn(axis));
        st->initialized = true;
    }

    if (cmd->params_version != st->applied_params_version) {
        pid_apply_params(&st->pid, &cmd->pid_params);
        st->applied_params_version = cmd->params_version;
    }

    if (!drive_enabled) {
        pid_reset(&st->pid);
        write_motor_outputs(axis, opcomms_intcomm_MotorDirection_CW, 0);
        out.p_term = st->pid.proportional;
        out.i_term = st->pid.integrator;
        out.d_term = st->pid.differentiator;
        out.pid_output = st->pid.output;
        return out;
    }

    float pid_out = pid_update(
        &st->pid,
        target_raw,
        measured_raw,
        cmd->lower_limit_raw,
        cmd->upper_limit_raw,
        dt_sec
    );
    float total = pid_add_feedforward(&st->pid, pid_out, velocity_raw);

    opcomms_intcomm_MotorDirection dir = (total > 0.0f)
        ? opcomms_intcomm_MotorDirection_CW
        : opcomms_intcomm_MotorDirection_CCW;
    uint16_t pwm = (uint16_t)fabsf(total);
    write_motor_outputs(axis, dir, pwm);

    out.motor_dir = dir;
    out.motor_pwm = pwm;
    out.p_term = st->pid.proportional;
    out.i_term = st->pid.integrator;
    out.d_term = st->pid.differentiator;
    out.pid_output = st->pid.output;
    out.feedforward = st->pid.params.Kv * velocity_raw;
    out.total_output = total;
    return out;
}
