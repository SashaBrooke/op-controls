/**
 * @file motion_profile.h
 * @brief Setpoint profiles on a straight line (no wrap-around).
 *
 * Callers map raw encoder angles onto a line that does not wrap inside the
 * range they move through, and map the profile position back afterwards.
 */

#ifndef MOTION_PROFILE_H
#define MOTION_PROFILE_H

#include <stdbool.h>

typedef struct {
    float pos;     /**< Profile position (units of the caller's line) */
    float vel;     /**< Profile velocity (units / sec) */
    bool  active;  /**< `false` until started from a measured position */
} motion_profile_t;

/** @brief Stop at once: the next step starts again from the measured position. */
void motion_profile_reset(motion_profile_t *p);

/**
 * @brief Steps a trapezoidal profile towards `goal`, accelerating and
 *        decelerating at `a_max` with velocity limited to `v_max`.
 * @return The new profile position.
 */
float motion_profile_trapezoidal(motion_profile_t *p, float goal, float measured,
                                 float v_max, float a_max, float dt);

/**
 * @brief Steps the profile at velocity `v_target`, reached at `a_max`.
 *        Used where the goal is unknown (seeking a limit switch).
 * @return The new profile position.
 */
float motion_profile_velocity(motion_profile_t *p, float v_target, float measured,
                              float a_max, float dt);

/**
 * @brief Steps the profile towards a goal that may be moving at `goal_vel`.
 *
 * Aims for the goal's velocity plus the fastest approach that can still stop
 * on the goal at `a_max` (sqrt(2 * a_max * distance)), limited to `v_max`, and
 * changes velocity by at most `a_max` per second. With `goal_vel` 0 this is the
 * same accelerate / cruise / decelerate shape as the trapezoidal profile.
 *
 * Velocity is also limited so the profile can always stop before `lower` and
 * `upper` (pass -INFINITY / INFINITY for none), and the position never passes
 * them.
 *
 * @return The new profile position.
 */
float motion_profile_track(motion_profile_t *p, float goal, float goal_vel, float measured,
                           float v_max, float a_max, float lower, float upper, float dt);

/** @brief `true` once the profile is at rest on `goal`. */
bool motion_profile_at_goal(const motion_profile_t *p, float goal);

#endif // MOTION_PROFILE_H
