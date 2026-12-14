#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "tasks/comm_rx_task.h"
#include "task_context.h"
#include "comms/packet.h"
#include "comms/transport.h"

void comm_rx_task(void *pvParameters) {
    task_context_t *ctx = (task_context_t *)pvParameters;

    uint8_t rx_buf[MAX_WIRE_FRAME_SIZE];
    size_t rx_idx = 0;
    raw_pb_frame_t raw_pb;
    uint8_t chunk[64];

    for (;;) {
        // Sleep until the transport has data (50ms fallback timeout)
        comms_transport_wait_rx(50);

        size_t n;
        while ((n = comms_transport_read(chunk, sizeof(chunk))) > 0) {
            for (size_t i = 0; i < n; i++) {
                uint8_t byte_in = chunk[i];
                if (byte_in == 0x00) {
                    // End-of-frame delimiter reached
                    if (rx_idx > 0) {
                        if (packet_unframe(rx_buf, rx_idx, &raw_pb)) {
                            xQueueSend(ctx->rxQueue, &raw_pb, pdMS_TO_TICKS(5));
                        }
                        rx_idx = 0;
                    }
                } else if (rx_idx < sizeof(rx_buf)) {
                    rx_buf[rx_idx++] = byte_in;
                } else {
                    // Buffer overflow protection: discard corrupted frame and wait for next 0x00
                    rx_idx = 0;
                }
            }
        }
    }
}
