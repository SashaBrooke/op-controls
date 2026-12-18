#include <stddef.h>

#include "gimbal/gimbal_homing.h"

gimbal_homing_start_e gimbal_homing_start(gimbal_state_t *state) {
    if (state->gimbal_mode == opcomms_intcomm_GimbalMode_HOMING) {
        return GIMBAL_HOMING_ALREADY_ACTIVE;
    }
    if (state->gimbal_mode != opcomms_intcomm_GimbalMode_FREE) {
        return GIMBAL_HOMING_NOT_FREE;
    }

    // Old limits must not outlive a new run, whether or not it succeeds
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        gimbal_axis_state_t *ax = &state->axes[i];
        ax->lower_limit       = GIMBAL_DEFAULT_UNSET_ROM;
        ax->upper_limit       = GIMBAL_DEFAULT_UNSET_ROM;
        ax->lower_hw_limit    = GIMBAL_DEFAULT_UNSET_ROM;
        ax->upper_hw_limit    = GIMBAL_DEFAULT_UNSET_ROM;
        ax->homing_phase      = opcomms_intcomm_HomingPhase_IDLE;
        gimbal_axis_set_setpoint(ax, GIMBAL_DEFAULT_UNSET_ROM, 0.0f);
    }
    state->homing_seq++;
    state->gimbal_mode = opcomms_intcomm_GimbalMode_HOMING;
    return GIMBAL_HOMING_STARTED;
}

static bool all_present_done(const gimbal_state_t *state, const gimbal_homing_run_t *run) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        if (gimbal_axis_present((opcomms_intcomm_Axis)i) && !run->done[i]) {
            return false;
        }
    }
    return true;
}

static void apply_results(gimbal_state_t *state, const gimbal_homing_run_t *run) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        gimbal_axis_state_t *ax = &state->axes[i];
        if (!gimbal_axis_present((opcomms_intcomm_Axis)i)) {
            continue;
        }
        const homing_result_t *r = &run->results[i];
        ax->lower_hw_limit    = r->hw_lower_raw;
        ax->upper_hw_limit    = r->hw_upper_raw;
        ax->lower_limit       = r->sw_lower_raw;
        ax->upper_limit       = r->sw_upper_raw;
        gimbal_axis_set_setpoint(ax, r->final_raw, 0.0f);
    }
}

static bool return_to_free(gimbal_state_t *state) {
    if (state->gimbal_mode != opcomms_intcomm_GimbalMode_HOMING) {
        return false;
    }
    state->gimbal_mode = opcomms_intcomm_GimbalMode_FREE;
    return true;
}

gimbal_homing_apply_t gimbal_homing_apply_event(gimbal_state_t *state,
                                                gimbal_homing_run_t *run,
                                                const homing_event_t *evt) {
    gimbal_homing_apply_t out = {0};
    if (state == NULL || run == NULL || evt == NULL ||
        evt->axis >= _opcomms_intcomm_Axis_ARRAYSIZE ||
        evt->seq != state->homing_seq ||
        !gimbal_axis_present(evt->axis)) {
        return out;
    }

    if (run->seq != evt->seq) {
        *run = (gimbal_homing_run_t){ .seq = evt->seq };
    }

    gimbal_axis_state_t *ax = &state->axes[evt->axis];
    out.status_changed = (ax->homing_phase != evt->phase);
    ax->homing_phase = evt->phase;

    if (evt->phase == opcomms_intcomm_HomingPhase_DONE) {
        run->done[evt->axis] = true;
        run->results[evt->axis] = evt->result;

        if (all_present_done(state, run)) {
            apply_results(state, run);
            out.publish = true;
            if (return_to_free(state)) {
                out.status_changed = true;
            }
        }
    } else if (evt->phase == opcomms_intcomm_HomingPhase_FAILED) {
        if (return_to_free(state)) {
            out.publish = true;
            out.status_changed = true;
        }
    }

    return out;
}
