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
#include "health/health_monitor.h"
#include "health/motor_watchdog.h"
#include "health/stall_detection.h"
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
    opcomms_intcomm_HomingPhase homing_phases[_opcomms_intcomm_Axis_ARRAYSIZE] = {0};

    stall_detector_t health_stall = {0};
    motor_watchdog_enable_hardware();

    for (;;) {
        gpio_put(CONTROLS_DEBUG_PIN, 1);

        xQueuePeek(ctx->controlCmdQueue, &ctrl_in, 0);

        uint64_t now_us = time_us_64();
        float dt = compute_clamped_dt_sec(now_us, &prev_time_us);

        control_output_t ctrl_out = {0};

        sensor_reading_t readings[_opcomms_intcomm_Axis_ARRAYSIZE];
        limit_status_t limits[_opcomms_intcomm_Axis_ARRAYSIZE];
        uint32_t cycle_faults = 0U;
        opcomms_intcomm_GimbalMode active_mode = opcomms_intcomm_GimbalMode_FREE;

        // Check every axis before driving any, so one fault stops them all
        for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
            opcomms_intcomm_Axis axis = (opcomms_intcomm_Axis)i;

            sensor_reading_t sens = sensor_module_step(axis, gimbal, now_us);
            if (sens.mask_changed &&
                xQueueSend(ctx->faultQueue, &sens.fault, 0) == pdTRUE) {
                sensor_module_fault_sent(axis, &sens.fault);
            }

            limit_status_t lim = limit_module_step(
                axis, ctrl_in.axes[i].mode, homing_phases[axis], now_us
            );
            if (lim.mask_changed &&
                xQueueSend(ctx->faultQueue, &lim.fault, 0) == pdTRUE) {
                limit_module_fault_sent(axis, &lim.fault);
            }

            readings[i] = sens;
            limits[i]   = lim;
            cycle_faults |= sens.fault_mask | lim.fault_mask;
            if (ctrl_in.axes[i].mode != opcomms_intcomm_GimbalMode_FREE) {
                active_mode = ctrl_in.axes[i].mode;
            }
        }

        stall_status_t watch = health_stall_step(
            &health_stall, active_mode, health_monitor_get_heartbeat(), now_us
        );
        if (watch.mask_changed &&
            xQueueSend(ctx->faultQueue, &watch.fault, 0) == pdTRUE) {
            stall_fault_sent(&health_stall, &watch.fault);
        }
        cycle_faults |= watch.fault_mask;

        // Raised by the watchdog interrupt; only obeyed here
        bool stalled = motor_watchdog_stall_latched(active_mode == opcomms_intcomm_GimbalMode_FREE);

        for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
            opcomms_intcomm_Axis axis = (opcomms_intcomm_Axis)i;
            const axis_control_input_t *axis_cmd = &ctrl_in.axes[i];
            const sensor_reading_t sens = readings[i];
            const limit_status_t lim = limits[i];

            motion_plan_t plan = motion_module_step(
                axis,
                axis_cmd,
                cycle_faults != 0U || stalled,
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
        motor_watchdog_feed();

        gpio_put(CONTROLS_DEBUG_PIN, 0);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SECS2MSECS(FREQ2PERIOD(CONTROLS_FREQ))));
    }
}
