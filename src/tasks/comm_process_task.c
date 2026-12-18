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
#include "tasks/control_mailbox.h"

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
                    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
                        ctx->gimbal->state.axes[i].position = latest_out.axes[i].measured_raw;
                    }
                }

                command_dispatch(&cmd, ctx->gimbal, &ack);

                // Publish updated targets/parameters to Core 1 control loop
                control_mailbox_publish(ctx);

                xSemaphoreGive(ctx->gimbalMutex);

                if (command_encode_ack(&ack, &tx_wire)) {
                    xQueueSend(ctx->txQueue, &tx_wire, pdMS_TO_TICKS(10));
                }
            }
        }
    }
}
