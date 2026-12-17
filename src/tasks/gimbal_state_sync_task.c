#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "tasks/gimbal_state_sync_task.h"
#include "tasks/control_mailbox.h"
#include "task_context.h"
#include "gimbal/gimbal_homing.h"
#include "comms/packet.h"
#include "comms/proto_codec.h"

void gimbal_state_sync_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    gimbal_homing_run_t run = {0};
    homing_event_t evt;
    wire_frame_t tx_wire;

    for (;;) {
        if (xQueueReceive(ctx->homingEventQueue, &evt, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        xSemaphoreTake(ctx->gimbalMutex, portMAX_DELAY);
        const gimbal_state_t *state = &ctx->gimbal->state;
        gimbal_homing_apply_t applied = gimbal_homing_apply_event(&ctx->gimbal->state, &run, &evt);
        if (applied.publish) {
            control_mailbox_publish(ctx);
        }
        bool send_status = applied.status_changed && state->status_stream;
        opcomms_intcomm_GimbalMode mode = state->gimbal_mode;
        opcomms_intcomm_HomingPhase pan_phase  = state->axes[opcomms_intcomm_Axis_PAN].homing_phase;
        opcomms_intcomm_HomingPhase tilt_phase = state->axes[opcomms_intcomm_Axis_TILT].homing_phase;
        xSemaphoreGive(ctx->gimbalMutex);

        // Sent on every change, not just at the stream rate, so no phase is missed
        if (send_status && proto_encode_gimbal_status(mode, pan_phase, tilt_phase, &tx_wire)) {
            xQueueSend(ctx->txQueue, &tx_wire, 0);
        }
    }
}
