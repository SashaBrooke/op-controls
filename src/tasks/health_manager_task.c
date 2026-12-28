#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "tasks/health_manager_task.h"
#include "tasks/control_mailbox.h"
#include "task_context.h"
#include "task_manager.h"
#include "hardware_configuration.h"
#include "controls/control_types.h"
#include "gimbal/gimbal.h"
#include "comms/link_monitor.h"
#include "comms/packet.h"
#include "comms/fault_report.h"
#include "comms/transport.h"
#include "health/health_monitor.h"
#include "software_configuration.h"

static link_monitor_t s_link;

/* Enforce safe gimbal state. Caller must hold gimbalMutex */
static void enforce_safety_disarm(task_context_t *ctx) {
    if (ctx->gimbal->state.gimbal_mode != opcomms_intcomm_GimbalMode_FREE) {
        ctx->gimbal->state.gimbal_mode = opcomms_intcomm_GimbalMode_FREE;
        control_mailbox_publish(ctx);  // Every axis FREE
    }
}

static void handle_event(task_context_t *ctx, const fault_event_t *evt) {
    // One lock, so an arm command cannot slip in between these steps
    xSemaphoreTake(ctx->gimbalMutex, portMAX_DELAY);
    health_monitor_record(evt);
    if (health_monitor_should_disarm(evt)) {
        enforce_safety_disarm(ctx);
    }
    xSemaphoreGive(ctx->gimbalMutex);
}

/* Queue a report when one is due. If TX is full, it is retried next period */
static void send_fault_report(task_context_t *ctx) {
    opcomms_intcomm_FaultReport report;
    wire_frame_t tx_wire;

    // TX drops frames with no host, so keep what was raised until there is one
    if (!comms_transport_is_up()) {
        return;
    }

    uint32_t now_ms = (uint32_t)pdTICKS_TO_MS(xTaskGetTickCount());
    if (health_monitor_get_report(&report, now_ms) &&
        fault_report_encode(&report, &tx_wire) &&
        xQueueSend(ctx->txQueue, &tx_wire, 0) == pdTRUE) {
        health_monitor_report_sent(now_ms);
    }
}

/* Stepped here, not in the comms tasks, so link loss is caught even if they hang */
static void check_comms_link(task_context_t *ctx) {
    link_status_t status = link_monitor_step(&s_link, comms_transport_is_up(),
                                             time_us_64());
    if (status.mask_changed) {
        handle_event(ctx, &status.event);
        link_monitor_event_sent(&s_link, &status.event);
    }
}

/* Health & fault supervisor running on Core 0 */
void health_manager_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    fault_event_t evt;

    link_monitor_init(&s_link, time_us_64());

    for (;;) {
        // Wake at least every period so the heartbeat keeps advancing
        if (xQueueReceive(ctx->faultQueue, &evt, pdMS_TO_TICKS(HEALTH_MANAGER_PERIOD_MS)) == pdTRUE) {
            handle_event(ctx, &evt);

            // Drain the rest of the burst, bounded so a noisy source cannot hold us here
            for (size_t i = 1; i < FAULT_QUEUE_LEN && xQueueReceive(ctx->faultQueue, &evt, 0) == pdTRUE; i++) {
                handle_event(ctx, &evt);
            }
        }

        check_comms_link(ctx);
        send_fault_report(ctx);
        gpio_put(FAULT_DEBUG_PIN, health_monitor_get_active_faults() != 0U);
        health_monitor_beat();
    }
}
