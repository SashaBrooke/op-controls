#include "tusb.h"

#include "pico/stdlib.h"
#include "hardware/irq.h"

#include "tasks/usb_task.h"
#include "hardware_configuration.h"

void tud_mount_cb(void) {
    gpio_put(USB_DEBUG_PIN, 1);
}

void tud_umount_cb(void) {
    gpio_put(USB_DEBUG_PIN, 0);
}

void usb_task(void *pvParameters) {
    (void)pvParameters;

    tusb_init();

    // Must be <= FreeRTOS syscall priority because TinyUSB calls xQueueSendFromISR
    irq_set_priority(USBCTRL_IRQ, PICO_LOWEST_IRQ_PRIORITY);

    for (;;) {
        tud_task();
    }
}
