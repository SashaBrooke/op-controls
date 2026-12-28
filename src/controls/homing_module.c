#include <stddef.h>
#include <math.h>

#include "controls/homing_module.h"
#include "controls/motion_profile.h"
#include "utils/rotary_utils.h"

/*
 * Positions with a `_u` suffix are unwrapped: measured from where the run
 * started, counting whole turns, so they never jump at the encoder's zero.
 */
typedef struct {
    homing_params_t  defaults; /**< As initialised; full_turn is 0 until then: never runs */
    homing_params_t  params;   /**< This run: defaults with tuned speeds applied */
    opcomms_intcomm_HomingPhase phase;
    uint32_t         seq;
    uint64_t         start_us;

    motion_profile_t profile;
    float            prev_raw;
    float            meas_u;
    float            start_u;
    float            lower_u;
    float            upper_u;
    float            middle_u;
    float            hit_u;          /**< Where the switch being cleared tripped */

    bool             holding;        /**< Holding the trip angle after a switch trip */
    uint64_t         hold_until_us;
    bool             released;
    uint64_t         released_since_us;
    bool             settling;
    uint64_t         settled_since_us;
    bool             stopping;       /**< Full turn found: coming to rest */
    bool             ready;          /**< Settled at the final position, waiting to finish */
    float            final_u;        /**< Final position: held from ready until FREE */

    homing_result_t  result;

    opcomms_intcomm_HomingPhase sent_phase;
    uint32_t         sent_seq;
    uint32_t         sent_warning_mask;
    uint32_t         unsent_raised;
} homing_axis_state_t;

static homing_axis_state_t s_homing_state[_opcomms_intcomm_Axis_ARRAYSIZE] = {0};

static bool phase_is_running(opcomms_intcomm_HomingPhase phase) {
    return phase >= opcomms_intcomm_HomingPhase_SEEK_LOWER &&
           phase <= opcomms_intcomm_HomingPhase_SEEK_MIDDLE;
}

static uint32_t axis_warning_bit(opcomms_intcomm_Axis axis) {
    if (axis == opcomms_intcomm_Axis_PAN) {
        return warning_bit_mask(opcomms_intcomm_WarningBit_PAN_HOMING_FAILED);
    }
    if (axis == opcomms_intcomm_Axis_TILT) {
        return warning_bit_mask(opcomms_intcomm_WarningBit_TILT_HOMING_FAILED);
    }
    return 0U;
}

static void start_run(homing_axis_state_t *st, const homing_input_t *in) {
    homing_params_t params = st->defaults;
    opcomms_intcomm_HomingPhase sent_phase = st->sent_phase;
    uint32_t sent_seq = st->sent_seq;
    uint32_t sent_warning_mask = st->sent_warning_mask;
    uint32_t unsent_raised = st->unsent_raised;

    // Tuned speeds apply from the next run, never part way through one
    if (in->seek_vel > 0.0f) {
        params.seek_vel = in->seek_vel;
    }
    if (in->accel > 0.0f) {
        params.accel = in->accel;
    }

    *st = (homing_axis_state_t){
        .defaults = st->defaults,
        .params   = params,
        .phase    = opcomms_intcomm_HomingPhase_SEEK_LOWER,
        .seq      = in->seq,
        .start_us = in->now_us,
        .prev_raw = in->measured_raw,
        .meas_u   = in->measured_raw,
        .start_u  = in->measured_raw,
        .sent_phase = sent_phase,
        .sent_seq = sent_seq,
        .sent_warning_mask = sent_warning_mask,
        .unsent_raised = unsent_raised,
    };
}

static void track_measured(homing_axis_state_t *st, float measured_raw) {
    float delta = 0.0f;
    calculate_rotary_error(&delta, st->prev_raw, measured_raw, st->params.full_turn);
    st->meas_u += delta;
    st->prev_raw = measured_raw;
}

static void fail(homing_axis_state_t *st) {
    st->phase = opcomms_intcomm_HomingPhase_FAILED;
    motion_profile_reset(&st->profile);
}

/*
 * Stop at once and hold the angle where the switch tripped (drive on), so the
 * axis is pulled back rather than coasting further past the switch
 */
static void trip_stop(homing_axis_state_t *st, uint64_t now_us) {
    motion_profile_reset(&st->profile);
    st->hit_u = st->meas_u;
    st->holding = true;
    st->hold_until_us = now_us + st->params.stop_hold_us;
    st->released = false;
}

static bool released_debounced(homing_axis_state_t *st, bool pressed, uint64_t now_us) {
    if (pressed) {
        st->released = false;
        return false;
    }
    if (!st->released) {
        st->released = true;
        st->released_since_us = now_us;
    }
    return (now_us - st->released_since_us) >= st->params.release_debounce_us;
}

static bool settled(homing_axis_state_t *st, float goal_u, uint64_t now_us) {
    if (fabsf(st->meas_u - goal_u) > st->params.settle_tol) {
        st->settling = false;
        return false;
    }
    if (!st->settling) {
        st->settling = true;
        st->settled_since_us = now_us;
    }
    return (now_us - st->settled_since_us) >= st->params.settle_time_us;
}

static bool cleared_too_far(const homing_axis_state_t *st) {
    return fabsf(st->meas_u - st->hit_u) > st->params.max_clear_dist;
}

/* Fixed speed, but never further ahead than max_lead, so a jam cannot wind up a big jump */
static float seek(homing_axis_state_t *st, float vel, float dt) {
    float pos = motion_profile_velocity(&st->profile, vel, st->meas_u, st->params.accel, dt);
    if (pos > st->meas_u + st->params.max_lead) {
        pos = st->meas_u + st->params.max_lead;
    } else if (pos < st->meas_u - st->params.max_lead) {
        pos = st->meas_u - st->params.max_lead;
    }
    st->profile.pos = pos;
    return pos;
}

static float to_middle(homing_axis_state_t *st, float dt) {
    return motion_profile_trapezoidal(&st->profile, st->middle_u, st->meas_u,
                                      st->params.seek_vel, st->params.accel, dt);
}

static void finish_limited(homing_axis_state_t *st) {
    float n = st->params.full_turn;
    st->result = (homing_result_t){
        .continuous   = false,
        .hw_lower_raw = wrap_rotary(st->lower_u, n),
        .hw_upper_raw = wrap_rotary(st->upper_u, n),
        .sw_lower_raw = wrap_rotary(st->lower_u + st->params.soft_limit_offset, n),
        .sw_upper_raw = wrap_rotary(st->upper_u - st->params.soft_limit_offset, n),
        .final_raw    = wrap_rotary(st->middle_u, n),
    };
    st->phase = opcomms_intcomm_HomingPhase_DONE;
}

static void finish_continuous(homing_axis_state_t *st, float final_u) {
    st->result = (homing_result_t){
        .continuous   = true,
        .hw_lower_raw = GIMBAL_360_ROM,
        .hw_upper_raw = GIMBAL_360_ROM,
        .sw_lower_raw = GIMBAL_360_ROM,
        .sw_upper_raw = GIMBAL_360_ROM,
        .final_raw    = wrap_rotary(final_u, st->params.full_turn),
    };
    st->phase = opcomms_intcomm_HomingPhase_DONE;
}

/* Returns the target (unwrapped) and whether to drive this cycle */
static bool run_phase(homing_axis_state_t *st, const homing_input_t *in, float *target_u) {
    uint64_t now = in->now_us;
    float dt = in->dt_sec;
    st->ready = false;

    if (st->holding) {
        if (now < st->hold_until_us) {
            *target_u = st->hit_u;  // Profile is reset, so no feedforward while holding
            return true;
        }
        st->holding = false;
    }

    switch (st->phase) {
        case opcomms_intcomm_HomingPhase_SEEK_LOWER:
            if (st->stopping) {
                if (in->at_lower) {
                    // A switch after a full turn without one: something is wrong
                    trip_stop(st, now);
                    fail(st);
                    return false;
                }
                *target_u = motion_profile_velocity(&st->profile, 0.0f, st->meas_u,
                                                    st->params.accel, dt);
                if (st->profile.vel == 0.0f && settled(st, *target_u, now)) {
                    st->final_u = *target_u;
                    st->ready = true;  // Holds here until every axis is ready
                }
                return true;
            }
            if (in->at_lower) {
                st->lower_u = st->meas_u;
                trip_stop(st, now);
                st->phase = opcomms_intcomm_HomingPhase_CLEAR_LOWER;
                *target_u = st->hit_u;
                return true;
            }
            if (st->start_u - st->meas_u >= st->params.full_turn + st->params.full_turn_margin) {
                st->stopping = true;
                *target_u = motion_profile_velocity(&st->profile, 0.0f, st->meas_u,
                                                    st->params.accel, dt);
                return true;
            }
            *target_u = seek(st, -st->params.seek_vel, dt);
            return true;

        case opcomms_intcomm_HomingPhase_CLEAR_LOWER:
            if (cleared_too_far(st)) {
                fail(st);
                return false;
            }
            if (released_debounced(st, in->at_lower, now)) {
                st->phase = opcomms_intcomm_HomingPhase_SEEK_UPPER;
            }
            *target_u = seek(st, st->params.seek_vel, dt);
            return true;

        case opcomms_intcomm_HomingPhase_SEEK_UPPER: {
            if (in->at_upper) {
                st->upper_u = st->meas_u;
                trip_stop(st, now);
                float rom = st->upper_u - st->lower_u;
                if (rom < st->params.min_rom || rom >= st->params.full_turn) {
                    fail(st);
                    return false;
                }
                st->middle_u = st->lower_u + 0.5f * rom;
                st->phase = opcomms_intcomm_HomingPhase_CLEAR_UPPER;
                *target_u = st->hit_u;
                return true;
            }
            if (st->meas_u - st->lower_u >= st->params.full_turn + st->params.full_turn_margin) {
                fail(st);  // Lower switch but no upper one
                return false;
            }
            *target_u = seek(st, st->params.seek_vel, dt);
            return true;
        }

        case opcomms_intcomm_HomingPhase_CLEAR_UPPER:
            if (cleared_too_far(st)) {
                fail(st);
                return false;
            }
            if (released_debounced(st, in->at_upper, now)) {
                st->phase = opcomms_intcomm_HomingPhase_SEEK_MIDDLE;
            }
            *target_u = to_middle(st, dt);
            return true;

        case opcomms_intcomm_HomingPhase_SEEK_MIDDLE:
            *target_u = to_middle(st, dt);
            if (motion_profile_at_goal(&st->profile, st->middle_u) &&
                settled(st, st->middle_u, now)) {
                st->final_u = st->middle_u;
                st->ready = true;  // Holds here until every axis is ready
            }
            return true;

        default:
            return false;
    }
}

static void fill_reports(opcomms_intcomm_Axis axis, homing_axis_state_t *st,
                         homing_output_t *out, uint64_t now_us) {
    out->phase = st->phase;

    if (st->phase != st->sent_phase || st->seq != st->sent_seq) {
        out->event_pending = true;
        out->event = (homing_event_t){
            .axis  = axis,
            .seq   = st->seq,
            .phase = st->phase,
        };
        if (st->phase == opcomms_intcomm_HomingPhase_DONE) {
            out->event.result = st->result;
        }
    }

    uint32_t mask = (st->phase == opcomms_intcomm_HomingPhase_FAILED) ? axis_warning_bit(axis) : 0U;
    st->unsent_raised |= mask & ~st->sent_warning_mask;
    if (mask != st->sent_warning_mask || st->unsent_raised != 0U) {
        out->warning_changed = true;
        out->warning = (fault_event_t){
            .timestamp_us        = now_us,
            .source              = FAULT_SOURCE_HOMING,
            .axis                = axis,
            .warning_mask        = mask,
            .raised_warning_mask = st->unsent_raised,
        };
    }
}

void homing_module_init(opcomms_intcomm_Axis axis, const homing_params_t *params) {
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE) {
        return;
    }
    s_homing_state[axis] = (homing_axis_state_t){
        .phase = opcomms_intcomm_HomingPhase_IDLE,
        .sent_phase = opcomms_intcomm_HomingPhase_IDLE,
    };
    if (params != NULL && params->full_turn > 0.0f) {
        s_homing_state[axis].defaults = *params;
        s_homing_state[axis].params = *params;
    }
}

bool homing_module_finish(opcomms_intcomm_Axis axis) {
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE) {
        return false;
    }
    homing_axis_state_t *st = &s_homing_state[axis];
    if (!st->ready || !phase_is_running(st->phase)) {
        return false;
    }
    if (st->stopping) {
        finish_continuous(st, st->final_u);
    } else {
        finish_limited(st);
    }
    st->ready = false;
    return true;
}

void homing_module_event_sent(opcomms_intcomm_Axis axis, const homing_event_t *evt) {
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || evt == NULL) {
        return;
    }
    s_homing_state[axis].sent_phase = evt->phase;
    s_homing_state[axis].sent_seq = evt->seq;
}

void homing_module_warning_sent(opcomms_intcomm_Axis axis, const fault_event_t *evt) {
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || evt == NULL) {
        return;
    }
    s_homing_state[axis].sent_warning_mask = evt->warning_mask;
    s_homing_state[axis].unsent_raised = 0U;
}

opcomms_intcomm_HomingPhase homing_module_phase(opcomms_intcomm_Axis axis,
                                                opcomms_intcomm_GimbalMode mode,
                                                uint32_t seq) {
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE) {
        return opcomms_intcomm_HomingPhase_IDLE;
    }
    const homing_axis_state_t *st = &s_homing_state[axis];
    if (mode != opcomms_intcomm_GimbalMode_HOMING) {
        return phase_is_running(st->phase) ? opcomms_intcomm_HomingPhase_IDLE : st->phase;
    }
    return (seq != st->seq) ? opcomms_intcomm_HomingPhase_SEEK_LOWER : st->phase;
}

homing_output_t homing_module_step(opcomms_intcomm_Axis axis, const homing_input_t *in) {
    homing_output_t out = {0};
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || in == NULL) {
        return out;
    }

    homing_axis_state_t *st = &s_homing_state[axis];
    out.target_raw = in->measured_raw;

    if (in->mode != opcomms_intcomm_GimbalMode_HOMING) {
        if (phase_is_running(st->phase)) {
            st->phase = opcomms_intcomm_HomingPhase_IDLE;  // Aborted
        }
        motion_profile_reset(&st->profile);
        fill_reports(axis, st, &out, in->now_us);
        return out;
    }

    if (in->seq != st->seq) {
        start_run(st, in);
        if (st->params.full_turn <= 0.0f) {
            fail(st);  // Not initialised: never drive
        }
    }

    if (phase_is_running(st->phase)) {
        track_measured(st, in->measured_raw);

        float target_u = st->meas_u;
        // An axis waiting for the others is not the one taking too long
        if (!st->ready && in->now_us - st->start_us > st->params.timeout_us) {
            fail(st);
        } else if (in->fault_active) {
            // Faults disarm, which ends the run. Until then, drive off
            st->ready = false;
            st->settling = false;
            motion_profile_reset(&st->profile);
        } else if (run_phase(st, in, &target_u)) {
            out.drive_enabled = true;
            out.target_raw = wrap_rotary(target_u, st->params.full_turn);
            out.velocity_raw = st->profile.vel;
        }
    } else if (st->phase == opcomms_intcomm_HomingPhase_DONE && !in->fault_active) {
        // Keep holding the final position until the gimbal goes FREE
        track_measured(st, in->measured_raw);
        out.drive_enabled = true;
        out.target_raw = wrap_rotary(st->final_u, st->params.full_turn);
    } else {
        motion_profile_reset(&st->profile);
    }
    out.ready = st->ready;

    fill_reports(axis, st, &out, in->now_us);
    return out;
}
