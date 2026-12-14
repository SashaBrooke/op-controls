#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "tasks/comm_process_task.h"
#include "controls/control_types.h"
#include "task_context.h"
#include "comms/packet.h"
#include "comms/proto_codec.h"
#include "comms/command.h"

/* Process incoming commands, update control mailbox, and queue Ack responses */
void comm_process_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;

    raw_pb_frame_t raw_pb;
    opcomms_intcomm_Command cmd;
    opcomms_intcomm_Ack ack;
    wire_frame_t tx_wire;
    control_output_t latest_out;

    for (;;) {
        if (xQueueReceive(ctx->rxQueue, &raw_pb, portMAX_DELAY) == pdTRUE) {
            if (proto_decode_command(&raw_pb, &cmd)) {
                xSemaphoreTake(ctx->gimbalMutex, portMAX_DELAY);

                // Refresh current encoder position from latest Core 1 telemetry snapshot
                if (xQueuePeek(ctx->controlOutputQueue, &latest_out, 0) == pdTRUE) {
                    ctx->gimbal->state.pan_position = latest_out.axes[opcomms_intcomm_Axis_PAN].measured_raw;
                }

                command_dispatch(&cmd, ctx->gimbal, &ack);

                // Publish updated targets/parameters to Core 1 control loop
                control_input_t ctrl_in = {0};
                xQueuePeek(ctx->controlCmdQueue, &ctrl_in, 0);

                ctrl_in.axes[opcomms_intcomm_Axis_PAN] = (axis_control_input_t){
                    .mode            = ctx->gimbal->state.gimbal_mode,
                    .setpoint_raw    = ctx->gimbal->state.pan_position_setpoint,
                    .lower_limit_raw = ctx->gimbal->state.pan_lower_limit,
                    .upper_limit_raw = ctx->gimbal->state.pan_upper_limit,
                    .pid_params      = ctx->gimbal->state.pan_pid_params,
                    .motion_params   = ctrl_in.axes[opcomms_intcomm_Axis_PAN].motion_params,
                    .params_version  = ctx->gimbal->state.params_version,
                };
                xQueueOverwrite(ctx->controlCmdQueue, &ctrl_in);

                xSemaphoreGive(ctx->gimbalMutex);

                if (proto_encode_ack(&ack, &tx_wire)) {
                    xQueueSend(ctx->txQueue, &tx_wire, pdMS_TO_TICKS(10));
                }
            }
        }
    }
}
