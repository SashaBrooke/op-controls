#ifndef MOTION_MODULE_H
#define MOTION_MODULE_H

#include <stdbool.h>
#include "controls/control_types.h"

typedef struct {
    float          target_raw;
    bool           drive_enabled;
    homing_phase_e homing_phase;
} motion_plan_t;

void motion_module_init(void);

motion_plan_t motion_module_step(
    gimbal_axis_e axis,
    const axis_control_input_t *cmd,
    bool limit_fault_latched,
    bool sensor_healthy,
    bool at_lower_limit,
    bool at_upper_limit,
    float measured_raw,
    float dt_sec
);

#endif // MOTION_MODULE_H
