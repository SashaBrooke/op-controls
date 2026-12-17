#ifndef MOTION_MODULE_H
#define MOTION_MODULE_H

#include <stdbool.h>
#include "controls/control_types.h"

typedef struct {
    float target_raw;
    bool  drive_enabled;
} motion_plan_t;

/**
 * @brief Resets one axis. Until called with a positive `full_turn_raw`, the
 *        axis is never driven.
 * @param full_turn_raw Raw units in one turn (axis_counts_per_turn()).
 */
void motion_module_init(opcomms_intcomm_Axis axis, float full_turn_raw);

/**
 * @brief Plans the next target in ARMED mode. In any other mode (or with a
 *        fault active) the drive is off and the profile restarts from the
 *        measured position next time.
 */
motion_plan_t motion_module_step(
    opcomms_intcomm_Axis axis,
    const axis_control_input_t *cmd,
    bool fault_active,
    float measured_raw,
    float dt_sec
);

#endif // MOTION_MODULE_H
