#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "pico/stdlib.h"

#include "tasks/control_task.h"
#include "controls/control_types.h"
#include "controls/sensor_module.h"
#include "controls/limit_module.h"
#include "controls/motion_module.h"
#include "controls/controller_module.h"
#include "utils/time_utils.h"
#include "hardware_configuration.h"
#include "software_configuration.h"
#include "task_context.h"

static float compute_clamped_dt_sec(uint64_t now_us, uint64_t *prev_time_us) {
    float dt = (float)USECS2SECS(now_us - *prev_time_us);
    *prev_time_us = now_us;

    if (dt <= MIN_CONTROLS_DT || dt > MAX_CONTROLS_DT) {
        return FREQ2PERIOD(CONTROLS_FREQ);
    }
    return dt;
}

void control_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    gimbal_t *gimbal = ctx->gimbal;

    sensor_module_init();
    limit_module_init();
    motion_module_init();
    controller_module_init(gimbal);

    TickType_t last = xTaskGetTickCount();
    uint64_t prev_time_us = time_us_64();

    control_input_t ctrl_in = {0};
    homing_phase_e homing_phases[GIMBAL_AXIS_COUNT] = {0};

    for (;;) {
        gpio_put(CONTROLS_DEBUG_PIN, 1);

        xQueuePeek(ctx->controlCmdQueue, &ctrl_in, 0);

        uint64_t now_us = time_us_64();
        float dt = compute_clamped_dt_sec(now_us, &prev_time_us);

        control_output_t ctrl_out = {0};

        for (size_t i = 0; i < GIMBAL_AXIS_COUNT; i++) {
            gimbal_axis_e axis = (gimbal_axis_e)i;
            const axis_control_input_t *axis_cmd = &ctrl_in.axes[i];

            sensor_reading_t sens = sensor_module_step(axis, gimbal, now_us);
            if (sens.mask_changed) {
                xQueueSend(ctx->faultQueue, &sens.fault, 0);
            }

            limit_status_t lim = limit_module_step(
                axis, axis_cmd->mode, homing_phases[axis], now_us
            );
            if (lim.mask_changed) {
                xQueueSend(ctx->faultQueue, &lim.fault, 0);
            }

            motion_plan_t plan = motion_module_step(
                axis,
                axis_cmd,
                lim.fault_latched,
                sens.healthy,
                lim.at_lower,
                lim.at_upper,
                sens.raw_angle,
                dt
            );
            homing_phases[axis] = plan.homing_phase;

            controller_actuation_t act = controller_module_step(
                axis, gimbal, axis_cmd, sens.raw_angle, plan.target_raw, plan.drive_enabled, dt
            );

            ctrl_out.axes[i] = (axis_control_output_t){
                .measured_raw = sens.raw_angle,
                .setpoint_raw = plan.target_raw,
                .motor_pwm    = act.motor_pwm,
                .motor_dir    = act.motor_dir,
                .p_term       = act.p_term,
                .i_term       = act.i_term,
                .d_term       = act.d_term,
                .pid_output   = act.pid_output,
                .homing_phase = plan.homing_phase,
            };
        }

        xQueueOverwrite(ctx->controlOutputQueue, &ctrl_out);

        gpio_put(CONTROLS_DEBUG_PIN, 0);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SECS2MSECS(FREQ2PERIOD(CONTROLS_FREQ))));
    }
}
