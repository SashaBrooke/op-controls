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

limit_status_t limit_module_step(
    opcomms_intcomm_Axis axis,
    opcomms_intcomm_GimbalMode mode,
    opcomms_intcomm_HomingPhase homing_phase,
    uint64_t now_us
);

#endif // LIMIT_MODULE_H
