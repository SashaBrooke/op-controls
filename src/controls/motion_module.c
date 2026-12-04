#include <stddef.h>
#include <math.h>
#include "controls/motion_module.h"

typedef struct {
    float          pos;
    float          vel;
    bool           active;
    homing_phase_e homing_phase;
} motion_axis_state_t;

static motion_axis_state_t s_motion_state[GIMBAL_AXIS_COUNT] = {0};

static float step_trapezoidal_profile(
    motion_axis_state_t *st,
    float goal_pos,
    float measured_pos,
    const motion_params_t *params,
    float dt_sec
) {
    if (dt_sec <= 0.0f) {
        return st->active ? st->pos : measured_pos;
    }

    float v_max = (params != NULL && params->max_vel > 0.0f) ? params->max_vel : 4000.0f;
    float a_max = (params != NULL && params->max_accel > 0.0f) ? params->max_accel : 12000.0f;

    if (!st->active) {
        st->pos = measured_pos;
        st->vel = 0.0f;
        st->active = true;
    }

    float dist = goal_pos - st->pos;
    float abs_dist = fabsf(dist);
    float sign = (dist >= 0.0f) ? 1.0f : -1.0f;
    float stopping_dist = (st->vel * st->vel) / (2.0f * a_max);

    if (abs_dist <= 0.5f && fabsf(st->vel) <= (a_max * dt_sec)) {
        st->pos = goal_pos;
        st->vel = 0.0f;
        return st->pos;
    }

    if (stopping_dist >= abs_dist) {
        float decel_step = a_max * dt_sec;
        if (fabsf(st->vel) <= decel_step) {
            st->vel = 0.0f;
        } else {
            st->vel -= (st->vel > 0.0f ? 1.0f : -1.0f) * decel_step;
        }
    } else {
        st->vel += sign * a_max * dt_sec;
        if (st->vel > v_max) {
            st->vel = v_max;
        } else if (st->vel < -v_max) {
            st->vel = -v_max;
        }
    }

    float next_pos = st->pos + st->vel * dt_sec;
    if ((dist > 0.0f && next_pos > goal_pos) || (dist < 0.0f && next_pos < goal_pos)) {
        next_pos = goal_pos;
        st->vel = 0.0f;
    }

    st->pos = next_pos;
    return st->pos;
}

static float step_constant_drive_profile(
    motion_axis_state_t *st,
    float measured_pos,
    float homing_speed_raw_per_sec,
    float dt_sec
) {
    if (!st->active) {
        st->pos = measured_pos;
        st->active = true;
    }

    st->vel = homing_speed_raw_per_sec;
    if (dt_sec > 0.0f) {
        st->pos += st->vel * dt_sec;
    }
    return st->pos;
}

void motion_module_init(void) {
    for (size_t i = 0; i < GIMBAL_AXIS_COUNT; i++) {
        s_motion_state[i] = (motion_axis_state_t){
            .pos = 0.0f,
            .vel = 0.0f,
            .active = false,
            .homing_phase = HOMING_PHASE_IDLE,
        };
    }
}

motion_plan_t motion_module_step(
    gimbal_axis_e axis,
    const axis_control_input_t *cmd,
    bool limit_fault_latched,
    bool sensor_healthy,
    bool at_lower_limit,
    bool at_upper_limit,
    float measured_raw,
    float dt_sec
) {
    motion_plan_t plan = {
        .target_raw = measured_raw,
        .drive_enabled = false,
        .homing_phase = HOMING_PHASE_IDLE,
    };

    if (axis >= GIMBAL_AXIS_COUNT || cmd == NULL) {
        return plan;
    }

    motion_axis_state_t *st = &s_motion_state[axis];

    switch (cmd->mode) {
        case GIMBAL_MODE_ARMED:
            if (!limit_fault_latched && sensor_healthy) {
                st->homing_phase = HOMING_PHASE_IDLE;
                plan.target_raw = step_trapezoidal_profile(
                    st, cmd->setpoint_raw, measured_raw, &cmd->motion_params, dt_sec
                );
                plan.drive_enabled = true;
                plan.homing_phase = st->homing_phase;
                return plan;
            }
            /* fallthrough to safe stop if fault-latched or sensor unhealthy */
            /* fallthrough */

        case GIMBAL_MODE_HOMING:
            if (cmd->mode == GIMBAL_MODE_HOMING && sensor_healthy && !limit_fault_latched) {
                if (st->homing_phase == HOMING_PHASE_IDLE) {
                    st->homing_phase = HOMING_PHASE_SEEK_LOWER;
                }

                if (st->homing_phase == HOMING_PHASE_SEEK_LOWER) {
                    if (at_lower_limit) {
                        st->active = false;
                        st->vel = 0.0f;
                        st->homing_phase = HOMING_PHASE_SEEK_UPPER;
                    } else {
                        plan.target_raw = step_constant_drive_profile(
                            st, measured_raw, -500.0f, dt_sec
                        );
                        plan.drive_enabled = true;
                        plan.homing_phase = st->homing_phase;
                        return plan;
                    }
                }

                if (st->homing_phase == HOMING_PHASE_SEEK_UPPER) {
                    if (at_upper_limit) {
                        st->active = false;
                        st->vel = 0.0f;
                        st->homing_phase = HOMING_PHASE_DONE;
                    } else {
                        plan.target_raw = step_constant_drive_profile(
                            st, measured_raw, 500.0f, dt_sec
                        );
                        plan.drive_enabled = true;
                        plan.homing_phase = st->homing_phase;
                        return plan;
                    }
                }

                if (st->homing_phase == HOMING_PHASE_DONE) {
                    st->active = false;
                    st->vel = 0.0f;
                    plan.target_raw = measured_raw;
                    plan.drive_enabled = false;
                    plan.homing_phase = st->homing_phase;
                    return plan;
                }
            }

            st->active = false;
            st->vel = 0.0f;
            plan.target_raw = measured_raw;
            plan.drive_enabled = false;
            plan.homing_phase = st->homing_phase;
            return plan;

        case GIMBAL_MODE_FREE:
        default:
            st->pos = measured_raw;
            st->vel = 0.0f;
            st->active = false;
            st->homing_phase = HOMING_PHASE_IDLE;
            plan.target_raw = measured_raw;
            plan.drive_enabled = false;
            plan.homing_phase = st->homing_phase;
            return plan;
    }
}
