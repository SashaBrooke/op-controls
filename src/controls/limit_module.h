#ifndef LIMIT_MODULE_H
#define LIMIT_MODULE_H

#include <stdint.h>
#include <stdbool.h>

#include "gimbal/gimbal_state.h"
#include "controls/control_types.h"
#include "health/health_types.h"

typedef struct {
    bool          at_lower;
    bool          at_upper;
    bool          fault_latched;
    bool          mask_changed;
    uint32_t      fault_mask;
    fault_event_t fault;
} limit_status_t;

void limit_module_init(void);

/**
 * @brief Call once a step's fault event has been queued. Until then, each step
 *        keeps reporting `mask_changed` so the event is offered again.
 */
void limit_module_fault_sent(opcomms_intcomm_Axis axis, const fault_event_t *evt);

/**
 * @brief Reads the switches and raises limit faults. A pressed switch is a
 *        fault in every mode, except the one homing is seeking or clearing.
 *
 * - FREE: any pressed switch, at once; clears once released for
 *   LIMIT_RELEASE_DEBOUNCE_US. Not latched. It blocks arming and homing, so a
 *   run never starts on a switch (move off it by hand first).
 * - Armed: either switch. Latched until FREE, after which the FREE rule
 *   applies (still a fault while pressed).
 * - Homing: the switch opposite the one being sought or cleared, or either
 *   when no switch is expected (seek middle, done, idle, failed). Latched.
 * - Both at once: always.
 *
 * Presses are acted on immediately in every mode: only clearing waits.
 *
 * @param homing_phase The phase this cycle (homing_module_phase()).
 */
limit_status_t limit_module_step(
    opcomms_intcomm_Axis axis,
    opcomms_intcomm_GimbalMode mode,
    opcomms_intcomm_HomingPhase homing_phase,
    uint64_t now_us
);

#endif // LIMIT_MODULE_H
