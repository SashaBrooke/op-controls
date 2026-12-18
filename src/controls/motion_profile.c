#include <stddef.h>
#include <math.h>

#include "controls/motion_profile.h"

#define GOAL_SNAP_DIST 0.5f  // Within this of the goal, and slow enough, snap onto it

static void start_if_inactive(motion_profile_t *p, float measured) {
    if (!p->active) {
        p->pos = measured;
        p->vel = 0.0f;
        p->active = true;
    }
}

void motion_profile_reset(motion_profile_t *p) {
    if (p == NULL) {
        return;
    }
    p->vel = 0.0f;
    p->active = false;
}

float motion_profile_trapezoidal(motion_profile_t *p, float goal, float measured,
                                 float v_max, float a_max, float dt) {
    if (p == NULL) {
        return measured;
    }
    start_if_inactive(p, measured);
    if (dt <= 0.0f || v_max <= 0.0f || a_max <= 0.0f) {
        return p->pos;
    }

    float dist = goal - p->pos;
    float abs_dist = fabsf(dist);
    float sign = (dist >= 0.0f) ? 1.0f : -1.0f;
    float stopping_dist = (p->vel * p->vel) / (2.0f * a_max);

    if (abs_dist <= GOAL_SNAP_DIST && fabsf(p->vel) <= (a_max * dt)) {
        p->pos = goal;
        p->vel = 0.0f;
        return p->pos;
    }

    if (stopping_dist >= abs_dist) {
        float decel_step = a_max * dt;
        if (fabsf(p->vel) <= decel_step) {
            p->vel = 0.0f;
        } else {
            p->vel -= (p->vel > 0.0f ? 1.0f : -1.0f) * decel_step;
        }
    } else {
        p->vel += sign * a_max * dt;
        if (p->vel > v_max) {
            p->vel = v_max;
        } else if (p->vel < -v_max) {
            p->vel = -v_max;
        }
    }

    float next_pos = p->pos + p->vel * dt;
    if ((dist > 0.0f && next_pos > goal) || (dist < 0.0f && next_pos < goal)) {
        next_pos = goal;
        p->vel = 0.0f;
    }

    p->pos = next_pos;
    return p->pos;
}

float motion_profile_velocity(motion_profile_t *p, float v_target, float measured,
                              float a_max, float dt) {
    if (p == NULL) {
        return measured;
    }
    start_if_inactive(p, measured);
    if (dt <= 0.0f || a_max <= 0.0f) {
        return p->pos;
    }

    float dv = v_target - p->vel;
    float max_dv = a_max * dt;
    if (dv > max_dv) {
        dv = max_dv;
    } else if (dv < -max_dv) {
        dv = -max_dv;
    }
    p->vel += dv;
    p->pos += p->vel * dt;
    return p->pos;
}

/*
 * Fastest speed that can still stop within `dist` at `a_max`. Stepping the
 * position every `dt` adds about v * dt / 2 to the continuous stopping
 * distance v^2 / (2 a), so solve v^2 / (2 a) + v dt / 2 = dist for v.
 * Also never more than closes the gap in one step.
 */
static float stopping_speed(float dist, float a_max, float dt) {
    if (dist <= 0.0f) {
        return 0.0f;
    }
    float half_step = 0.5f * a_max * dt;
    float v = sqrtf(half_step * half_step + 2.0f * a_max * dist) - half_step;
    return fminf(v, dist / dt);
}

float motion_profile_track(motion_profile_t *p, float goal, float goal_vel, float measured,
                           float v_max, float a_max, float lower, float upper, float dt) {
    if (p == NULL) {
        return measured;
    }
    start_if_inactive(p, measured);
    if (dt <= 0.0f || v_max <= 0.0f || a_max <= 0.0f) {
        return p->pos;
    }

    float err = goal - p->pos;

    // A still goal, reached slowly enough: settle exactly on it
    if (goal_vel == 0.0f && fabsf(err) <= GOAL_SNAP_DIST && fabsf(p->vel) <= a_max * dt) {
        p->pos = goal;
        p->vel = 0.0f;
        return p->pos;
    }

    float v_des = goal_vel + copysignf(stopping_speed(fabsf(err), a_max, dt), err);
    v_des = fmaxf(-v_max, fminf(v_max, v_des));

    // Always able to stop before a bound
    v_des = fminf(v_des, stopping_speed(upper - p->pos, a_max, dt));
    v_des = fmaxf(v_des, -stopping_speed(p->pos - lower, a_max, dt));

    float max_dv = a_max * dt;
    p->vel += fmaxf(-max_dv, fminf(max_dv, v_des - p->vel));
    p->pos += p->vel * dt;

    if (p->pos > upper) {
        p->pos = upper;
        p->vel = fminf(p->vel, 0.0f);
    } else if (p->pos < lower) {
        p->pos = lower;
        p->vel = fmaxf(p->vel, 0.0f);
    }
    return p->pos;
}

bool motion_profile_at_goal(const motion_profile_t *p, float goal) {
    return p != NULL && p->active && p->vel == 0.0f && p->pos == goal;
}
