#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "tusb.h"

#include "FreeRTOS.h"
#include "task.h"

#include "comms/transport.h"
#include "hardware_configuration.h"
#include "software_configuration.h"

static TaskHandle_t volatile s_rx_task = NULL;

// TinyUSB callbacks, run from tud_task() in the comms service task

void tud_mount_cb(void) {
    gpio_put(USB_MNT_DEBUG_PIN, 1);
}

void tud_umount_cb(void) {
    gpio_put(USB_MNT_DEBUG_PIN, 0);
    gpio_put(USB_LINK_DEBUG_PIN, 0);  // No host can have the port open now
}

// The host opened or closed the port (DTR), as comms_transport_is_up() sees it
void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts) {
    (void)itf;
    (void)rts;
    gpio_put(USB_LINK_DEBUG_PIN, dtr);
}

void tud_cdc_rx_cb(uint8_t itf) {
    (void)itf;
    TaskHandle_t rx_task = s_rx_task;
    if (rx_task != NULL) {
        xTaskNotifyGive(rx_task);
    }
}

void comms_transport_init(void) {
    tusb_init();

    // Must be <= FreeRTOS syscall priority because TinyUSB calls xQueueSendFromISR
    irq_set_priority(USBCTRL_IRQ, PICO_LOWEST_IRQ_PRIORITY);
}

void comms_transport_service(uint32_t timeout_ms) {
    tud_task_ext(timeout_ms, false);
}

bool comms_transport_is_up(void) {
    // Connected means the host has the port open (DTR set), not just enumerated
    return tud_inited() && tud_mounted() && tud_cdc_connected();
}

void comms_transport_wait_rx(uint32_t timeout_ms) {
    s_rx_task = xTaskGetCurrentTaskHandle();
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms));
}

size_t comms_transport_read(uint8_t *buf, size_t len) {
    if (!tud_inited() || tud_cdc_available() == 0) {
        return 0;
    }
    return tud_cdc_read(buf, len);
}

bool comms_transport_send(const uint8_t *data, size_t len) {
    size_t sent = 0;
    uint8_t retries = 0;
    while (sent < len && retries < MAX_TX_RETRIES && comms_transport_is_up()) {
        sent += tud_cdc_write(data + sent, len - sent);
        if (sent < len) {
            tud_cdc_write_flush();
            vTaskDelay(pdMS_TO_TICKS(1));
            retries++;
        }
    }
    if (comms_transport_is_up()) {
        tud_cdc_write_flush();
    }
    return sent == len;
}
