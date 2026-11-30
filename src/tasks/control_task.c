#include <stdlib.h>
#include <math.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "pico/stdlib.h"
#include "hardware/pwm.h"

#include "tasks/control_task.h"
#include "gimbal/gimbal.h"
#include "sensors/as5600.h"
#include "utils/time_utils.h"
#include "hardware_configuration.h"
#include "software_configuration.h"
#include "task_context.h"

/* Real-time PID control loop */
void control_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    gimbal_t *gimbal = ctx->gimbal;

    // Timing trackers
    TickType_t last = xTaskGetTickCount();
    uint64_t prev_time_us = time_us_64();

    control_input_t ctrl_in = {0};
    uint32_t applied_params_version = 0;

    // Track last valid positions in case of encoder errors
    static float last_valid_pan_raw = 0.0f;

    // Faults
    bool limit_fault_latched = false;

    for (;;) {
        gpio_put(CONTROLS_DEBUG_PIN, 1);

        // Fetch latest control inputs from Core 0 without blocking
        xQueuePeek(ctx->controlCmdQueue, &ctrl_in, 0);

        // Clear the local fault latch once Core 0 has transitioned the gimbal to FREE
        if (ctrl_in.mode == GIMBAL_MODE_FREE) {
            limit_fault_latched = false;
        }

        // Apply new PID parameters if they have changed
        if (ctrl_in.params_version != applied_params_version) {
            pid_apply_params(&gimbal->engine.pan_position_controller, &ctrl_in.pan_pid_params);
            applied_params_version = ctrl_in.params_version;
        }

        // Read pan encoder in raw 12-bit counts
        int32_t pan_raw_angle = as5600_get_raw_angle(&gimbal->engine.pan_encoder);
        if (pan_raw_angle >= 0) {
            last_valid_pan_raw = (float)pan_raw_angle;
        } else {
            // TODO: Queue error packet and optionally disarm gimbal if encoder fails
        }
        float pan_pos_raw = last_valid_pan_raw;

        uint16_t pan_pwm = 0;
        uint8_t pan_dir = 0;

        // Dynamically compute dt based on actual elapsed time
        uint64_t now_us = time_us_64();
        float dt = (float)USECS2SECS(now_us - prev_time_us);
        prev_time_us = now_us;

        // Guard against first-iteration zero dt or long stalls/debugger pauses
        if (dt <= MIN_CONTROLS_DT || dt > MAX_CONTROLS_DT) {
            dt = FREQ2PERIOD(CONTROLS_FREQ);
        }

        bool at_pan_lower_limit = !gpio_get(PAN_LOWER_LIMIT_PIN);
        bool at_pan_upper_limit = !gpio_get(PAN_UPPER_LIMIT_PIN);
        bool limit_triggered    = at_pan_lower_limit || at_pan_upper_limit; // OR tilt limits (when added)

        // If a limit switch trips outside of homing, latch fault so we can disarm output
        if (limit_triggered && ctrl_in.mode != GIMBAL_MODE_HOMING) {
            if (!limit_fault_latched) {
                limit_fault_latched = true;

                // Report the fault to the health manager
                fault_event_t evt = {
                    .timestamp_us    = now_us,
                    .source          = FAULT_SOURCE_CONTROL,
                    .code            = at_pan_lower_limit // TODO: Extend to include tilt limits when added
                                    ? FAULT_CODE_PAN_LOWER_LIMIT_TRIPPED
                                    : FAULT_CODE_PAN_UPPER_LIMIT_TRIPPED,
                    .severity        = FAULT_SEVERITY_CRITICAL,
                    .requires_disarm = true,
                    .measured_raw    = pan_pos_raw,
                    .setpoint_raw    = ctrl_in.setpoint_raw,
                    .detail_code     = (at_pan_lower_limit ? (1 << 0) : 0) |
                                    (at_pan_upper_limit ? (1 << 1) : 0),
                };
                xQueueSend(ctx->faultQueue, &evt, 0);
            }
        }

        if (ctrl_in.mode == GIMBAL_MODE_ARMED && !limit_fault_latched) {
            float pan_pid_output = pid_update(
                &gimbal->engine.pan_position_controller,
                ctrl_in.setpoint_raw,
                pan_pos_raw,
                ctrl_in.lower_limit_raw,
                ctrl_in.upper_limit_raw,
                dt
            );
            // float pan_pwm_duty_cycle = pid_normalise_output(
            //     &gimbal->engine.pan_position_controller,
            //     -100.0f,
            //     100.0f
            // ); // TODO: standardise -100.0f and 100.0f into constants

            pan_dir = (pan_pid_output > 0.0f) ? AS5600_CLOCK_WISE : AS5600_COUNTERCLOCK_WISE;
            pan_pwm = (uint16_t)fabsf(pan_pid_output);

            gpio_put(PAN_MOTOR_DIR_PIN, pan_dir);
            pwm_set_gpio_level(PAN_PWM_PIN, pan_pwm);
        } else if (ctrl_in.mode == GIMBAL_MODE_HOMING) {
            // TODO: Implement homing logic
        } else {
            // If in GIMBAL_MODE_FREE or limit fault latched, disarm the motor output
            // and reset the PID controller
            pid_reset(&gimbal->engine.pan_position_controller);
            gpio_put(PAN_MOTOR_DIR_PIN, 0);     // Default dir
            pwm_set_gpio_level(PAN_PWM_PIN, 0); // Default pwm
        }

        // Publish telemetry snapshot to Core 0
        control_output_t ctrl_out = {
            .pan_position_raw = pan_pos_raw,
            .pan_setpoint_raw = ctrl_in.setpoint_raw,
            .pan_motor_pwm    = pan_pwm,
            .pan_motor_dir    = pan_dir,
            .pan_p_term       = gimbal->engine.pan_position_controller.proportional,
            .pan_i_term       = gimbal->engine.pan_position_controller.integrator,
            .pan_d_term       = gimbal->engine.pan_position_controller.differentiator,
            .pan_pid_output   = gimbal->engine.pan_position_controller.output,
            .limit_fault      = limit_fault_latched,
        };
        xQueueOverwrite(ctx->controlOutputQueue, &ctrl_out);

        gpio_put(CONTROLS_DEBUG_PIN, 0);

        vTaskDelayUntil(&last, pdMS_TO_TICKS(SECS2MSECS(FREQ2PERIOD(CONTROLS_FREQ))));
    }
}
