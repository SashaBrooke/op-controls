#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "tasks/health_manager_task.h"
#include "task_context.h"
#include "controls/control_types.h"
#include "gimbal/gimbal.h"
#include "comms/packet.h"
#include "comms/proto_codec.h"

static uint32_t s_source_masks[FAULT_SOURCE_SYSTEM + 1] = {0};

/* Enforce safe gimbal state when a fault requires disarming */
static void enforce_safety_disarm(task_context_t *ctx) {
    xSemaphoreTake(ctx->gimbalMutex, portMAX_DELAY);

    if (ctx->gimbal->state.gimbal_mode != GIMBAL_MODE_FREE) {
        ctx->gimbal->state.gimbal_mode = GIMBAL_MODE_FREE;

        control_input_t ctrl_in = {0};
        xQueuePeek(ctx->controlCmdQueue, &ctrl_in, 0);

        ctrl_in.axes[GIMBAL_AXIS_PAN].mode            = GIMBAL_MODE_FREE;
        ctrl_in.axes[GIMBAL_AXIS_PAN].setpoint_raw    = ctx->gimbal->state.pan_position_setpoint;
        ctrl_in.axes[GIMBAL_AXIS_PAN].lower_limit_raw = ctx->gimbal->state.pan_lower_limit;
        ctrl_in.axes[GIMBAL_AXIS_PAN].upper_limit_raw = ctx->gimbal->state.pan_upper_limit;
        ctrl_in.axes[GIMBAL_AXIS_PAN].pid_params      = ctx->gimbal->state.pan_pid_params;
        ctrl_in.axes[GIMBAL_AXIS_PAN].params_version  = ctx->gimbal->state.params_version;

        ctrl_in.axes[GIMBAL_AXIS_TILT].mode           = GIMBAL_MODE_FREE;

        xQueueOverwrite(ctx->controlCmdQueue, &ctrl_in);
    }

    xSemaphoreGive(ctx->gimbalMutex);
}

static void record_fault_event(const fault_event_t *evt) {
    if (evt == NULL || evt->source > FAULT_SOURCE_SYSTEM) {
        return;
    }
    s_source_masks[evt->source] = evt->active_mask;
}

/* Event-driven health & fault supervisor running on Core 0 */
void health_manager_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    fault_event_t evt;
    wire_frame_t tx_wire;

    for (;;) {
        if (xQueueReceive(ctx->faultQueue, &evt, portMAX_DELAY) == pdTRUE) {
            record_fault_event(&evt);

            if (evt.requires_disarm || fault_mask_has_faults(evt.active_mask)) {
                enforce_safety_disarm(ctx);
            }

            // TODO: Encode fault_event_t into opcomms Protobuf packet and send via ctx->txQueue:
            // if (proto_encode_fault(&evt, &tx_wire)) {
            //     xQueueSend(ctx->txQueue, &tx_wire, pdMS_TO_TICKS(10));
            // }
        }
    }
}
