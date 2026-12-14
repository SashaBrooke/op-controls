#include <stddef.h>
#include <stdatomic.h>
#include <string.h>
#include "health/health_monitor.h"
#include "software_configuration.h"

// Per source and axis, so one report cannot overwrite another. Writer only
static uint32_t s_warning_masks[FAULT_SOURCE_COUNT][_opcomms_intcomm_Axis_ARRAYSIZE];
static uint32_t s_fault_masks[FAULT_SOURCE_COUNT][_opcomms_intcomm_Axis_ARRAYSIZE];

// Combined masks published to readers
static _Atomic uint32_t s_active_warnings;
static _Atomic uint32_t s_active_faults;
static _Atomic uint32_t s_heartbeat;

// Everything active at any point since the last report. Writer only
static uint32_t s_raised_warnings;
static uint32_t s_raised_faults;
static bool     s_report_pending;
static uint32_t s_last_report_ms;

static void publish_active_masks(void) {
    uint32_t warnings = 0U;
    uint32_t faults = 0U;
    for (size_t source = 0; source < FAULT_SOURCE_COUNT; source++) {
        for (size_t axis = 0; axis < _opcomms_intcomm_Axis_ARRAYSIZE; axis++) {
            warnings |= s_warning_masks[source][axis];
            faults   |= s_fault_masks[source][axis];
        }
    }
    atomic_store(&s_active_warnings, warnings);
    atomic_store(&s_active_faults, faults);
}

void health_monitor_reset(void) {
    memset(s_warning_masks, 0, sizeof(s_warning_masks));
    memset(s_fault_masks, 0, sizeof(s_fault_masks));
    publish_active_masks();
    s_raised_warnings = 0U;
    s_raised_faults = 0U;
    s_report_pending = false;
    s_last_report_ms = 0U;
}

void health_monitor_record(const fault_event_t *evt) {
    if (evt == NULL || evt->source >= FAULT_SOURCE_COUNT ||
        evt->axis >= _opcomms_intcomm_Axis_ARRAYSIZE) {
        return;
    }
    s_warning_masks[evt->source][evt->axis] = evt->warning_mask;
    s_fault_masks[evt->source][evt->axis]   = evt->fault_mask;
    publish_active_masks();

    s_raised_warnings |= evt->warning_mask | evt->raised_warning_mask;
    s_raised_faults   |= evt->fault_mask | evt->raised_fault_mask;
    s_report_pending = true;
}

bool health_monitor_should_disarm(const fault_event_t *evt) {
    return evt != NULL && (evt->fault_mask | evt->raised_fault_mask) != 0U;
}

uint32_t health_monitor_get_active_warnings(void) {
    return atomic_load(&s_active_warnings);
}

uint32_t health_monitor_get_active_faults(void) {
    return atomic_load(&s_active_faults);
}

bool health_monitor_get_report(opcomms_intcomm_FaultReport *report, uint32_t now_ms) {
    report->active_warnings = health_monitor_get_active_warnings();
    report->active_faults   = health_monitor_get_active_faults();
    report->raised_warnings = s_raised_warnings;
    report->raised_faults   = s_raised_faults;
    // Unsigned subtraction stays correct when the counter wraps
    return s_report_pending || (now_ms - s_last_report_ms) >= HEALTH_REPORT_PERIOD_MS;
}

void health_monitor_report_sent(uint32_t now_ms) {
    s_last_report_ms = now_ms;
    s_raised_warnings = health_monitor_get_active_warnings();
    s_raised_faults   = health_monitor_get_active_faults();
    s_report_pending = false;
}

void health_monitor_beat(void) {
    // Single writer, so no atomic read-modify-write (not native on the M0+)
    atomic_store(&s_heartbeat, atomic_load(&s_heartbeat) + 1U);
}

uint32_t health_monitor_get_heartbeat(void) {
    return atomic_load(&s_heartbeat);
}
