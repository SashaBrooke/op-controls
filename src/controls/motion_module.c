#include <stddef.h>
#include <math.h>

#include "controls/motion_module.h"
#include "controls/motion_profile.h"
#include "utils/rotary_utils.h"

#define DEFAULT_MAX_VEL   4000.0f   // raw units / sec
#define DEFAULT_MAX_ACCEL 12000.0f  // raw units / sec^2

typedef struct {
    float            full_turn;  /**< Raw units in one turn; 0 until initialised */
    motion_profile_t profile;
    bool             bounded;  /**< Profile runs on the frame below, else unwrapped */
    float            origin;   /**< Raw angle at 0 on the frame */
    float            rom;      /**< Frame length (lower to upper limit) */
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
    float dt_sec
) {
    motion_plan_t plan = {
        .target_raw = measured_raw,
        .drive_enabled = false,
    };

    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || cmd == NULL) {
        return plan;
    }

    motion_axis_state_t *st = &s_motion_state[axis];

    if (cmd->mode != opcomms_intcomm_GimbalMode_ARMED || fault_active || st->full_turn <= 0.0f) {
        reset_axis(st);
        return plan;
    }

    float v_max = cmd->motion_params.max_vel > 0.0f ? cmd->motion_params.max_vel : DEFAULT_MAX_VEL;
    float a_max = cmd->motion_params.max_accel > 0.0f ? cmd->motion_params.max_accel : DEFAULT_MAX_ACCEL;

    bool bounded = limits_bounded(cmd);
    if (bounded) {
        float rom = wrap_rotary(cmd->upper_limit_raw - cmd->lower_limit_raw, st->full_turn);
        if (!st->bounded || st->origin != cmd->lower_limit_raw || st->rom != rom) {
            reset_axis(st);
        }
        st->bounded = true;
        st->origin = cmd->lower_limit_raw;
        st->rom = rom;

        float pos = motion_profile_trapezoidal(&st->profile,
                                               to_frame(st, cmd->setpoint_raw),
                                               to_frame(st, measured_raw),
                                               v_max, a_max, dt_sec);
        plan.target_raw = wrap_rotary(pos + st->origin, st->full_turn);
    } else {
        // Continuous (or unset) limits: take the shortest way round
        if (st->bounded) {
            reset_axis(st);
        }
        st->bounded = false;

        float pos = st->profile.active ? st->profile.pos : measured_raw;
        float error = 0.0f;
        calculate_rotary_error(&error, wrap_rotary(pos, st->full_turn),
                               cmd->setpoint_raw, st->full_turn);
        pos = motion_profile_trapezoidal(&st->profile, pos + error, measured_raw,
                                         v_max, a_max, dt_sec);

        // Keep the profile within one turn so it never loses float precision
        float wrapped = wrap_rotary(pos, st->full_turn);
        st->profile.pos = wrapped;
        plan.target_raw = wrapped;
    }

    plan.drive_enabled = true;
    return plan;
}
