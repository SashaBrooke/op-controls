#include "comms/link_monitor.h"
#include "software_configuration.h"

void link_monitor_init(link_monitor_t *mon, uint64_t now_us) {
    *mon = (link_monitor_t){ .last_up_us = now_us };
}

link_status_t link_monitor_step(link_monitor_t *mon, bool link_up, uint64_t now_us) {
    link_status_t status = {0};

    if (link_up) {
        mon->last_up_us = now_us;
    }
    uint64_t down_us = now_us - mon->last_up_us;

    uint32_t warnings = (down_us >= LINK_DOWN_WARNING_US)
        ? warning_bit_mask(opcomms_intcomm_WarningBit_COMMS_LINK_DOWN)
        : 0U;
    uint32_t faults = (down_us >= LINK_LOST_FAULT_US)
        ? fault_bit_mask(opcomms_intcomm_FaultBit_COMMS_LINK_LOST)
        : 0U;

    mon->unsent_raised_warnings |= warnings & ~mon->sent_warning_mask;
    mon->unsent_raised_faults   |= faults & ~mon->sent_fault_mask;

    if (warnings != mon->sent_warning_mask || faults != mon->sent_fault_mask ||
        mon->unsent_raised_warnings != 0U || mon->unsent_raised_faults != 0U) {
        status.mask_changed = true;
        status.event = (fault_event_t){
            .timestamp_us        = now_us,
            .source              = FAULT_SOURCE_COMMS,
            .axis                = opcomms_intcomm_Axis_PAN, // Not axis specific
            .warning_mask        = warnings,
            .fault_mask          = faults,
            .raised_warning_mask = mon->unsent_raised_warnings,
            .raised_fault_mask   = mon->unsent_raised_faults,
        };
    }
    return status;
}

void link_monitor_event_sent(link_monitor_t *mon, const fault_event_t *evt) {
    mon->sent_warning_mask      = evt->warning_mask;
    mon->sent_fault_mask        = evt->fault_mask;
    mon->unsent_raised_warnings = 0U;
    mon->unsent_raised_faults   = 0U;
}
