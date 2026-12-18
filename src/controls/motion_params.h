#ifndef MOTION_PARAMS_H
#define MOTION_PARAMS_H

/** Motion planner limits (raw units). Tunable per axis, saved in the config */
typedef struct {
    float max_vel;       /**< Armed moves and tracking (raw units / sec) */
    float max_accel;     /**< (raw units / sec^2) */
    float homing_vel;    /**< Homing seek speed and moves to the middle */
    float homing_accel;
} motion_params_t;

#endif // MOTION_PARAMS_H
