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
    uint32_t      active_mask;
    fault_event_t fault;
} limit_status_t;

void limit_module_init(void);

limit_status_t limit_module_step(
    gimbal_axis_e axis,
    gimbal_mode_e mode,
    homing_phase_e homing_phase,
    uint64_t now_us
);

#endif // LIMIT_MODULE_H
