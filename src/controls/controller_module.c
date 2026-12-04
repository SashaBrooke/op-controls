#include <math.h>

#include "pico/stdlib.h"
#include "hardware/pwm.h"

#include "controls/controller_module.h"
#include "sensors/as5600.h"
#include "hardware_configuration.h"

typedef struct {
    pid_controller_t pid;
    uint32_t         applied_params_version;
    bool             initialized;
} controller_axis_state_t;

static controller_axis_state_t s_ctrl_state[GIMBAL_AXIS_COUNT] = {0};

static void write_motor_outputs(gimbal_axis_e axis, uint8_t dir, uint16_t pwm) {
    if (axis == GIMBAL_AXIS_PAN) {
        gpio_put(PAN_MOTOR_DIR_PIN, dir);
        pwm_set_gpio_level(PAN_PWM_PIN, pwm);
    }
}

void controller_module_init(gimbal_t *gimbal) {
    for (size_t i = 0; i < GIMBAL_AXIS_COUNT; i++) {
        pid_params_t params = (gimbal != NULL) ? gimbal->config.pan_pid_params : (pid_params_t){0};
        s_ctrl_state[i] = (controller_axis_state_t){
            .pid = pid_setup(params, GIMBAL_360_ROM),
            .applied_params_version = 0,
            .initialized = true,
        };
    }
}

controller_actuation_t controller_module_step(
    gimbal_axis_e axis,
    gimbal_t *gimbal,
    const axis_control_input_t *cmd,
    float measured_raw,
    float target_raw,
    bool drive_enabled,
    float dt_sec
) {
    controller_actuation_t out = {0};
    if (axis >= GIMBAL_AXIS_COUNT || cmd == NULL) {
        return out;
    }

    controller_axis_state_t *st = &s_ctrl_state[axis];
    if (!st->initialized) {
        pid_params_t params = (gimbal != NULL) ? gimbal->config.pan_pid_params : (pid_params_t){0};
        st->pid = pid_setup(params, GIMBAL_360_ROM);
        st->initialized = true;
    }

    if (cmd->params_version != st->applied_params_version) {
        pid_apply_params(&st->pid, &cmd->pid_params);
        st->applied_params_version = cmd->params_version;
    }

    if (!drive_enabled) {
        pid_reset(&st->pid);
        write_motor_outputs(axis, 0, 0);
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

    uint8_t dir = (pid_out > 0.0f) ? AS5600_CLOCK_WISE : AS5600_COUNTERCLOCK_WISE;
    uint16_t pwm = (uint16_t)fabsf(pid_out);
    write_motor_outputs(axis, dir, pwm);

    out.motor_dir = dir;
    out.motor_pwm = pwm;
    out.p_term = st->pid.proportional;
    out.i_term = st->pid.integrator;
    out.d_term = st->pid.differentiator;
    out.pid_output = st->pid.output;
    return out;
}
