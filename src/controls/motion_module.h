#ifndef MOTION_MODULE_H
#define MOTION_MODULE_H

#include <stdbool.h>
#include "controls/control_types.h"

typedef struct {
    float target_raw;
    float velocity_raw;  /**< Planned velocity (raw units / sec), for feedforward */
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
 *        fault active, or invalid motion params) the drive is off and the
 *        profile restarts from the measured position next time.
 *
 * The setpoint can move: it is moved on at `setpoint_vel_raw` from when a new
 * `setpoint_seq` is first seen, and holds still once no new setpoint has come
 * for TRACKING_TARGET_TIMEOUT_US. The plan follows it within the motion
 * limits, and always slows in time to stop at the soft limits.
 */
motion_plan_t motion_module_step(
    opcomms_intcomm_Axis axis,
    const axis_control_input_t *cmd,
    bool fault_active,
    float measured_raw,
    float dt_sec,
    uint64_t now_us
);

#endif // MOTION_MODULE_H
