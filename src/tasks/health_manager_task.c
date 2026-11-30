#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "tasks/health_manager_task.h"
#include "task_context.h"
#include "gimbal/gimbal.h"
#include "comms/packet.h"
#include "comms/proto_codec.h"

/* Enforce safe gimbal state when a fault requires disarming */
static void enforce_safety_disarm(task_context_t *ctx) {
    xSemaphoreTake(ctx->gimbalMutex, portMAX_DELAY);

    if (ctx->gimbal->state.gimbal_mode != GIMBAL_MODE_FREE) {
        ctx->gimbal->state.gimbal_mode = GIMBAL_MODE_FREE;

        control_input_t ctrl_in = {
            .mode            = ctx->gimbal->state.gimbal_mode,
            .setpoint_raw    = ctx->gimbal->state.pan_position_setpoint,
            .lower_limit_raw = ctx->gimbal->state.pan_lower_limit,
            .upper_limit_raw = ctx->gimbal->state.pan_upper_limit,
            .pan_pid_params  = ctx->gimbal->state.pan_pid_params,
            .params_version  = ctx->gimbal->state.params_version,
        };
        xQueueOverwrite(ctx->controlCmdQueue, &ctrl_in);
    }

    xSemaphoreGive(ctx->gimbalMutex);
}

/* Event-driven health & fault supervisor running on Core 0 */
void health_manager_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    fault_event_t evt;
    wire_frame_t tx_wire;

    for (;;) {
        if (xQueueReceive(ctx->faultQueue, &evt, portMAX_DELAY) == pdTRUE) {
            if (evt.requires_disarm) {
                enforce_safety_disarm(ctx);
            }

            // TODO: Encode fault_event_t into opcomms Protobuf packet and send via ctx->txQueue:
            // if (proto_encode_fault(&evt, &tx_wire)) {
            //     xQueueSend(ctx->txQueue, &tx_wire, pdMS_TO_TICKS(10));
            // }
        }
    }
}
