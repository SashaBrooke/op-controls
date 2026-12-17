#include <stdint.h>
#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "tasks/stream_task.h"
#include "gimbal/gimbal.h"
#include "sensors/axis_encoder.h"
#include "controls/control_types.h"
#include "task_context.h"
#include "hardware_configuration.h"
#include "software_configuration.h"
#include "comms/packet.h"
#include "comms/proto_codec.h"
#include "utils/time_utils.h"

static void send_axis_streams(task_context_t *ctx, opcomms_intcomm_Axis axis,
                              const axis_control_output_t *out,
                              bool axis_en, bool pid_en, wire_frame_t *tx_wire) {
    float pos_deg = axis_raw_to_degrees(axis, out->measured_raw);
    float setpoint_deg = (out->setpoint_raw < 0.0f)
        ? out->setpoint_raw  // Unset marker, passed through
        : axis_raw_to_degrees(axis, out->setpoint_raw);

    if (axis_en &&
        proto_encode_axis_stream(axis, pos_deg, out->motor_dir, out->motor_pwm, tx_wire)) {
        xQueueSend(ctx->txQueue, tx_wire, 0);
    }

    if (pid_en &&
        proto_encode_pid_stream(axis, setpoint_deg, pos_deg,
                                out->p_term, out->i_term, out->d_term, out->pid_output,
                                tx_wire)) {
        xQueueSend(ctx->txQueue, tx_wire, 0);
    }
}

/* Periodically encode and queue enabled telemetry streams in degrees */
void stream_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    gimbal_t *gimbal = ctx->gimbal;

    TickType_t last = xTaskGetTickCount();
    wire_frame_t tx_wire;
    control_output_t ctrl_out = {0};

    for (;;) {
        uint16_t task_rate = 20; // Idle check rate (20 Hz) when streaming is disabled

        xSemaphoreTake(ctx->gimbalMutex, portMAX_DELAY);
        bool streaming       = gimbal->state.streaming;
        uint16_t stream_rate = gimbal->state.stream_rate;
        bool axis_en[_opcomms_intcomm_Axis_ARRAYSIZE] = {
            [opcomms_intcomm_Axis_PAN]  = gimbal->state.pan_axis_stream,
            [opcomms_intcomm_Axis_TILT] = gimbal->state.tilt_axis_stream,
        };
        bool pid_en[_opcomms_intcomm_Axis_ARRAYSIZE] = {
            [opcomms_intcomm_Axis_PAN]  = gimbal->state.pan_pid_stream,
            [opcomms_intcomm_Axis_TILT] = gimbal->state.tilt_pid_stream,
        };
        bool status_en       = gimbal->state.status_stream;
        opcomms_intcomm_GimbalMode mode         = gimbal->state.gimbal_mode;
        opcomms_intcomm_HomingPhase pan_phase  = gimbal->state.axes[opcomms_intcomm_Axis_PAN].homing_phase;
        opcomms_intcomm_HomingPhase tilt_phase = gimbal->state.axes[opcomms_intcomm_Axis_TILT].homing_phase;
        xSemaphoreGive(ctx->gimbalMutex);

        if (streaming && stream_rate > 0) {
            gpio_put(COMMS_DEBUG_PIN, 1);
            task_rate = stream_rate;

            // Peek latest control outputs without locking Core 1
            xQueuePeek(ctx->controlOutputQueue, &ctrl_out, 0);

            for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
                opcomms_intcomm_Axis axis = (opcomms_intcomm_Axis)i;
                if (gimbal_axis_present(axis)) {
                    send_axis_streams(ctx, axis, &ctrl_out.axes[i], axis_en[i], pid_en[i], &tx_wire);
                }
            }

            // Mode and homing phases (also sent on every change by the state sync task)
            if (status_en) {
                if (proto_encode_gimbal_status(mode, pan_phase, tilt_phase, &tx_wire)) {
                    xQueueSend(ctx->txQueue, &tx_wire, 0);
                }
            }

            gpio_put(COMMS_DEBUG_PIN, 0);
        }

        vTaskDelayUntil(&last, pdMS_TO_TICKS(SECS2MSECS(FREQ2PERIOD(task_rate))));
    }
}
