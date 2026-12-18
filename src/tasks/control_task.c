#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "pico/stdlib.h"

#include "tasks/control_task.h"
#include "controls/control_types.h"
#include "controls/sensor_module.h"
#include "controls/limit_module.h"
#include "controls/motion_module.h"
#include "controls/homing_module.h"
#include "controls/controller_module.h"
#include "health/health_monitor.h"
#include "health/motor_watchdog.h"
#include "health/stall_detection.h"
#include "sensors/axis_encoder.h"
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

/* Homing settings are in degrees; each axis works in its own encoder's counts */
static homing_params_t build_homing_params(float counts_per_turn) {
    const float c = counts_per_turn / 360.0f;  // counts per degree
    return (homing_params_t){
        .full_turn           = counts_per_turn,
        .seek_vel            = c * HOMING_SEEK_SPEED_DEG_S,
        .accel               = c * HOMING_ACCEL_DEG_S2,
        .max_lead            = c * HOMING_MAX_LEAD_DEG,
        .max_clear_dist      = c * HOMING_MAX_CLEAR_DEG,
        .soft_limit_offset   = c * HOMING_SOFT_LIMIT_OFFSET_DEG,
        .min_rom             = c * HOMING_MIN_ROM_DEG,
        .full_turn_margin    = c * HOMING_FULL_TURN_MARGIN_DEG,
        .settle_tol          = c * HOMING_SETTLE_TOL_DEG,
        .settle_time_us      = HOMING_SETTLE_TIME_US,
        .stop_hold_us        = HOMING_STOP_HOLD_US,
        .release_debounce_us = HOMING_RELEASE_DEBOUNCE_US,
        .timeout_us          = HOMING_TIMEOUT_US,
    };
}

void control_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    gimbal_t *gimbal = ctx->gimbal;

    sensor_module_init();
    limit_module_init();
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        opcomms_intcomm_Axis axis = (opcomms_intcomm_Axis)i;
        float counts = axis_counts_per_turn(axis);
        homing_params_t homing_params = build_homing_params(counts);
        motion_module_init(axis, counts);
        homing_module_init(axis, &homing_params);
    }
    controller_module_init(gimbal);

    TickType_t last = xTaskGetTickCount();
    uint64_t prev_time_us = time_us_64();

    control_input_t ctrl_in = {0};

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

            const axis_control_input_t *axis_cmd = &ctrl_in.axes[i];
            opcomms_intcomm_HomingPhase phase = homing_module_phase(
                axis, axis_cmd->mode, axis_cmd->homing_seq
            );
            limit_status_t lim = limit_module_step(
                axis, axis_cmd->mode, phase, now_us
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

        bool any_homing = false;
        bool all_homing_ready = true;

        for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
            opcomms_intcomm_Axis axis = (opcomms_intcomm_Axis)i;
            const axis_control_input_t *axis_cmd = &ctrl_in.axes[i];
            const sensor_reading_t sens = readings[i];
            const limit_status_t lim = limits[i];

            bool fault_active = cycle_faults != 0U || stalled;

            // Stepped in every mode, so leaving HOMING aborts a run
            homing_input_t homing_in = {
                .mode         = axis_cmd->mode,
                .seq          = axis_cmd->homing_seq,
                .fault_active = fault_active,
                .at_lower     = lim.at_lower,
                .at_upper     = lim.at_upper,
                .measured_raw = sens.raw_angle,
                .dt_sec       = dt,
                .now_us       = now_us,
                .seek_vel     = axis_cmd->motion_params.homing_vel,
                .accel        = axis_cmd->motion_params.homing_accel,
            };
            homing_output_t homing = homing_module_step(axis, &homing_in);
            if (homing.event_pending &&
                xQueueSend(ctx->homingEventQueue, &homing.event, 0) == pdTRUE) {
                homing_module_event_sent(axis, &homing.event);
            }
            if (homing.warning_changed &&
                xQueueSend(ctx->faultQueue, &homing.warning, 0) == pdTRUE) {
                homing_module_warning_sent(axis, &homing.warning);
            }

            motion_plan_t plan = motion_module_step(
                axis, axis_cmd, fault_active, sens.raw_angle, dt, now_us
            );
            if (axis_cmd->mode == opcomms_intcomm_GimbalMode_HOMING) {
                plan.target_raw    = homing.target_raw;
                plan.velocity_raw  = homing.velocity_raw;
                plan.drive_enabled = homing.drive_enabled && !fault_active;
                any_homing = true;
                all_homing_ready = all_homing_ready && homing.ready;
            }

            controller_actuation_t act = controller_module_step(
                axis, gimbal, axis_cmd, sens.raw_angle, plan.target_raw, plan.velocity_raw,
                plan.drive_enabled, dt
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
                .feedforward  = act.feedforward,
                .total_output = act.total_output,
                .setpoint_vel_raw = plan.velocity_raw,
            };
        }

        // Homing axes finish together, once all have settled at the same time
        if (any_homing && all_homing_ready) {
            for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
                if (ctrl_in.axes[i].mode == opcomms_intcomm_GimbalMode_HOMING) {
                    homing_module_finish((opcomms_intcomm_Axis)i);
                }
            }
        }

        xQueueOverwrite(ctx->controlOutputQueue, &ctrl_out);
        motor_watchdog_feed();

        gpio_put(CONTROLS_DEBUG_PIN, 0);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SECS2MSECS(FREQ2PERIOD(CONTROLS_FREQ))));
    }
}
