#include <stdint.h>
#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "tasks/stream_task.h"
#include "gimbal/gimbal.h"
#include "sensors/as5600.h"
#include "task_context.h"
#include "hardware_configuration.h"
#include "software_configuration.h"
#include "comms/packet.h"
#include "comms/proto_codec.h"
#include "utils/time_utils.h"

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
        bool pan_axis_en      = gimbal->state.pan_axis_stream;
        bool pan_pid_en      = gimbal->state.pan_pid_stream;
        xSemaphoreGive(ctx->gimbalMutex);

        if (streaming && stream_rate > 0) {
            gpio_put(COMMS_DEBUG_PIN, 1);
            task_rate = stream_rate;

            // Peek latest control outputs without locking Core 1
            xQueuePeek(ctx->controlOutputQueue, &ctrl_out, 0);

            float pan_pos_deg = as5600_raw_to_degrees(ctrl_out.pan_position_raw);
            float pan_setpoint_deg = (ctrl_out.pan_setpoint_raw == GIMBAL_DEFAULT_UNSET_ROM)
                ? (float)GIMBAL_DEFAULT_UNSET_ROM
                : as5600_raw_to_degrees(ctrl_out.pan_setpoint_raw);

            // Axis info stream
            if (pan_axis_en) {
                opcomms_intcomm_MotorDirection dir_enum = (ctrl_out.pan_motor_dir == 0)
                    ? opcomms_intcomm_MotorDirection_MOTOR_DIR_CW
                    : opcomms_intcomm_MotorDirection_MOTOR_DIR_CCW;

                if (proto_encode_axis_stream(opcomms_intcomm_Axis_AXIS_PAN,
                                             pan_pos_deg, dir_enum, ctrl_out.pan_motor_pwm,
                                             &tx_wire)) {
                    xQueueSend(ctx->txQueue, &tx_wire, 0);
                }
            }

            // PID debug stream
            if (pan_pid_en) {
                if (proto_encode_pid_stream(opcomms_intcomm_Axis_AXIS_PAN,
                                            pan_setpoint_deg, pan_pos_deg,
                                            ctrl_out.pan_p_term, ctrl_out.pan_i_term,
                                            ctrl_out.pan_d_term, ctrl_out.pan_pid_output,
                                            &tx_wire)) {
                    xQueueSend(ctx->txQueue, &tx_wire, 0);
                }
            }

            gpio_put(COMMS_DEBUG_PIN, 0);
        }

        vTaskDelayUntil(&last, pdMS_TO_TICKS(SECS2MSECS(FREQ2PERIOD(task_rate))));
    }
}
