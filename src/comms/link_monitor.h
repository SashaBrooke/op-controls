/**
 * @file link_monitor.h
 * @brief Raises a warning, then a fault, when the host link stays down.
 *
 * The one place link loss is judged. Stepped by the comms service task with
 * comms_transport_is_up(), so it is the same for every transport. Timing
 * starts at boot: no host by then counts as a lost link.
 */

#ifndef LINK_MONITOR_H
#define LINK_MONITOR_H

#include <stdint.h>
#include <stdbool.h>

#include "health/health_types.h"

typedef struct {
    uint64_t last_up_us;
    uint32_t sent_warning_mask;
    uint32_t sent_fault_mask;
    uint32_t unsent_raised_warnings;
    uint32_t unsent_raised_faults;
} link_monitor_t;

typedef struct {
    bool          mask_changed;
    fault_event_t event;
} link_status_t;

/** @brief Starts timing from `now_us` as if the link had just gone down. */
void link_monitor_init(link_monitor_t *mon, uint64_t now_us);

/**
 * @brief COMMS_LINK_DOWN warning once down for LINK_DOWN_WARNING_US, and
 *        COMMS_LINK_LOST fault once down for LINK_LOST_FAULT_US. Both clear
 *        as soon as the link is up.
 */
link_status_t link_monitor_step(link_monitor_t *mon, bool link_up, uint64_t now_us);

/** @brief Call once a step's event has been queued. */
void link_monitor_event_sent(link_monitor_t *mon, const fault_event_t *evt);

#endif // LINK_MONITOR_H
