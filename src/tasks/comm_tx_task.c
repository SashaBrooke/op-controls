#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "tasks/comm_tx_task.h"
#include "task_context.h"
#include "comms/packet.h"
#include "comms/transport.h"
#include "hardware_configuration.h"

void comm_tx_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;
    wire_frame_t packet;

    for (;;) {
        if (xQueueReceive(ctx->txQueue, &packet, portMAX_DELAY) == pdTRUE) {
            // Dropped while the link is down
            if (!comms_transport_is_up()) {
                continue;
            }

            gpio_put(COMMS_DEBUG_PIN, 1);
            comms_transport_send(packet.data, packet.len);
            gpio_put(COMMS_DEBUG_PIN, 0);
        }
    }
}
