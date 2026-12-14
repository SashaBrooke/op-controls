#include <stdatomic.h>

#include "pico/stdlib.h"
#include "hardware/watchdog.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "health/motor_watchdog.h"
#include "health/stall_detection.h"
#include "hardware_configuration.h"
#include "software_configuration.h"

static _Atomic uint32_t s_control_beats; // Written by the control task only
static _Atomic uint32_t s_flash_writes;  // Completed flash writes
static atomic_bool      s_flash_busy;
static atomic_bool      s_stall_latched;
static atomic_bool      s_stall_seen;    // Interrupt saw the current stall
static atomic_bool      s_stall_missed;  // Control task asks for it to be reported

// Control task only
static uint64_t s_last_feed_us;
static uint32_t s_last_flash_writes;

static stall_detector_t  s_stall;        // Timer interrupt only
static QueueHandle_t     s_fault_queue;
static repeating_timer_t s_timer;

static bool check_control_task(repeating_timer_t *timer) {
    (void)timer;

    uint32_t beats = atomic_load(&s_control_beats);
    if (beats == 0U || atomic_load(&s_flash_busy)) {
        return true; // Not started yet, or paused on purpose
    }

    if (atomic_load(&s_stall_missed)) {
        atomic_store(&s_stall_missed, false);
        control_stall_report_missed(&s_stall);
    }

    // A finished flash write counts as progress, so its pause is not a stall
    stall_status_t status = control_stall_step(
        &s_stall, beats + atomic_load(&s_flash_writes), time_us_64()
    );

    if (status.stalled) {
        disable_motor_outputs();
        atomic_store(&s_stall_latched, true);
        atomic_store(&s_stall_seen, true);
    }

    // If the queue is full, the next tick tries again
    BaseType_t woken = pdFALSE;
    if (status.mask_changed && s_fault_queue != NULL &&
        xQueueSendFromISR(s_fault_queue, &status.fault, &woken) == pdTRUE) {
        stall_fault_sent(&s_stall, &status.fault);
    }
    portYIELD_FROM_ISR(woken);

    return true; // Keep repeating
}

void motor_watchdog_start_timer(void) {
    bool started = add_repeating_timer_ms(-MOTOR_WATCHDOG_PERIOD_MS, check_control_task,
                                          NULL, &s_timer);
    configASSERT(started);
}

void motor_watchdog_report_to(QueueHandle_t fault_queue) {
    s_fault_queue = fault_queue;
}

void motor_watchdog_enable_hardware(void) {
    watchdog_enable(HARDWARE_WATCHDOG_TIMEOUT_MS, true); // Paused while debugging
}

void motor_watchdog_begin_flash_write(void) {
    atomic_store(&s_flash_busy, true);
    watchdog_enable(FLASH_WATCHDOG_TIMEOUT_MS, true);
}

void motor_watchdog_end_flash_write(void) {
    watchdog_enable(HARDWARE_WATCHDOG_TIMEOUT_MS, true);
    atomic_store(&s_flash_writes, atomic_load(&s_flash_writes) + 1U);
    atomic_store(&s_flash_busy, false);
}

void motor_watchdog_feed(void) {
    uint64_t now_us = time_us_64();
    bool first_feed = atomic_load(&s_control_beats) == 0U;

    // Single writer, so no atomic read-modify-write (not native on the M0+)
    atomic_store(&s_control_beats, atomic_load(&s_control_beats) + 1U);
    watchdog_update();

    // Read busy before the count: the writer updates the count before clearing busy
    bool flash_busy = atomic_load(&s_flash_busy);
    uint32_t flash_writes = atomic_load(&s_flash_writes);
    bool paused_for_flash = flash_busy || flash_writes != s_last_flash_writes;
    bool seen = atomic_load(&s_stall_seen);
    atomic_store(&s_stall_seen, false);

    // The interrupt could not run during this gap, so have it report now
    if (!first_feed &&
        control_stall_was_missed(now_us - s_last_feed_us, paused_for_flash, seen)) {
        atomic_store(&s_stall_latched, true);
        atomic_store(&s_stall_missed, true);
    }

    s_last_feed_us = now_us;
    s_last_flash_writes = flash_writes;
}

bool motor_watchdog_caused_reboot(void) {
    return watchdog_enable_caused_reboot();
}

bool motor_watchdog_stall_latched(bool free_mode) {
    if (free_mode) {
        atomic_store(&s_stall_latched, false);
    }
    return atomic_load(&s_stall_latched);
}
