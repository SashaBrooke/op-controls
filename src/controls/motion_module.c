#include <stddef.h>
#include <math.h>

#include "controls/motion_module.h"
#include "controls/motion_profile.h"
#include "utils/rotary_utils.h"
#include "software_configuration.h"

typedef struct {
    float            full_turn;  /**< Raw units in one turn; 0 until initialised */
    motion_profile_t profile;
    bool             bounded;  /**< Profile runs on the frame below, else unwrapped */
    float            origin;   /**< Raw angle at 0 on the frame */
    float            rom;      /**< Frame length (lower to upper limit) */

    bool             target_valid;
    uint32_t         target_seq;     /**< Setpoint the timing below belongs to */
    uint64_t         target_time_us; /**< When that setpoint was first seen */
} motion_axis_state_t;

static motion_axis_state_t s_motion_state[_opcomms_intcomm_Axis_ARRAYSIZE] = {0};

static bool limits_bounded(const axis_control_input_t *cmd) {
    return cmd->lower_limit_raw >= 0.0f && cmd->upper_limit_raw >= 0.0f &&
           cmd->lower_limit_raw != cmd->upper_limit_raw;
}

/*
 * Bounded axes run the profile on a frame that starts at the lower limit, so
 * it never wraps between the limits. Points outside the limits map to the
 * nearer end, so the profile never crosses the disallowed region.
 */
static float to_frame(const motion_axis_state_t *st, float raw) {
    float d = wrap_rotary(raw - st->origin, st->full_turn);
    if (d > st->rom + 0.5f * (st->full_turn - st->rom)) {
        d -= st->full_turn;
    }
    return d;
}

static void reset_axis(motion_axis_state_t *st) {
    motion_profile_reset(&st->profile);
}

/*
 * Seconds to move the target on by, and its velocity now. A target with no
 * update for TRACKING_TARGET_TIMEOUT_US stops where it had got to, so a lost
 * track or a silent host never leaves the gimbal chasing it.
 */
static float target_age(motion_axis_state_t *st, const axis_control_input_t *cmd,
                        uint64_t now_us, float *vel_out) {
    if (!st->target_valid || cmd->setpoint_seq != st->target_seq) {
        st->target_valid = true;
        st->target_seq = cmd->setpoint_seq;
        // NOTE: timed from when the control task first sees the setpoint, not
        // when the host measured it. Transport and processing latency is not
        // compensated yet (future work: the host could predict ahead, or
        // send a timestamp).
        st->target_time_us = now_us;
    }

    uint64_t age_us = now_us - st->target_time_us;
    *vel_out = cmd->setpoint_vel_raw;
    if (age_us > TRACKING_TARGET_TIMEOUT_US) {
        age_us = TRACKING_TARGET_TIMEOUT_US;
        *vel_out = 0.0f;
    }
    return (float)age_us * 1e-6f;
}

void motion_module_init(opcomms_intcomm_Axis axis, float full_turn_raw) {
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE) {
        return;
    }
    s_motion_state[axis] = (motion_axis_state_t){
        .full_turn = (full_turn_raw > 0.0f) ? full_turn_raw : 0.0f,
    };
}

motion_plan_t motion_module_step(
    opcomms_intcomm_Axis axis,
    const axis_control_input_t *cmd,
    bool fault_active,
    float measured_raw,
    float dt_sec,
    uint64_t now_us
) {
    motion_plan_t plan = {
        .target_raw = measured_raw,
        .velocity_raw = 0.0f,
        .drive_enabled = false,
    };

    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || cmd == NULL) {
        return plan;
    }

    motion_axis_state_t *st = &s_motion_state[axis];

    float v_max = cmd->motion_params.max_vel;
    float a_max = cmd->motion_params.max_accel;

    if (cmd->mode != opcomms_intcomm_GimbalMode_ARMED || fault_active ||
        st->full_turn <= 0.0f || !(v_max > 0.0f) || !(a_max > 0.0f)) {
        reset_axis(st);
        st->target_valid = false;  // Time the target afresh when armed again
        return plan;
    }

    float goal_vel = 0.0f;
    float age = target_age(st, cmd, now_us, &goal_vel);

    bool bounded = limits_bounded(cmd);
    if (bounded) {
        float rom = wrap_rotary(cmd->upper_limit_raw - cmd->lower_limit_raw, st->full_turn);
        if (!st->bounded || st->origin != cmd->lower_limit_raw || st->rom != rom) {
            reset_axis(st);
        }
        st->bounded = true;
        st->origin = cmd->lower_limit_raw;
        st->rom = rom;

        // Target moved on, but never past the soft limits
        float goal = to_frame(st, cmd->setpoint_raw) + cmd->setpoint_vel_raw * age;
        if (goal >= st->rom) {
            goal = st->rom;
            goal_vel = 0.0f;
        } else if (goal <= 0.0f) {
            goal = 0.0f;
            goal_vel = 0.0f;
        }

        // The soft limits are 0 and rom on this frame: always able to stop before them
        float pos = motion_profile_track(&st->profile, goal, goal_vel,
                                         to_frame(st, measured_raw),
                                         v_max, a_max, 0.0f, st->rom, dt_sec);
        plan.target_raw = wrap_rotary(pos + st->origin, st->full_turn);
    } else {
        // Continuous (or unset) limits: take the shortest way round
        if (st->bounded) {
            reset_axis(st);
        }
        st->bounded = false;

        float pos = st->profile.active ? st->profile.pos : measured_raw;
        float goal_raw = wrap_rotary(cmd->setpoint_raw + cmd->setpoint_vel_raw * age, st->full_turn);
        float error = 0.0f;
        calculate_rotary_error(&error, wrap_rotary(pos, st->full_turn), goal_raw, st->full_turn);
        pos = motion_profile_track(&st->profile, pos + error, goal_vel, measured_raw,
                                   v_max, a_max, -INFINITY, INFINITY, dt_sec);

        // Keep the profile within one turn so it never loses float precision
        float wrapped = wrap_rotary(pos, st->full_turn);
        st->profile.pos = wrapped;
        plan.target_raw = wrapped;
    }

    plan.velocity_raw = st->profile.vel;
    plan.drive_enabled = true;
    return plan;
}
