#include <stddef.h>
#include "pico/stdlib.h"

#include "controls/limit_module.h"
#include "hardware_configuration.h"
#include "software_configuration.h"

typedef struct {
    bool     fault_latched;       /**< Armed or homing: held until FREE */
    uint32_t latched_fault_mask;
    uint32_t free_fault_mask;     /**< FREE: switches pressed, until released for a while */
    uint64_t released_since_us[2]; /**< [lower, upper]: when each was seen released (0 = pressed) */
    uint32_t sent_fault_mask;
    uint32_t unsent_raised;
} limit_axis_state_t;

static limit_axis_state_t s_limit_state[_opcomms_intcomm_Axis_ARRAYSIZE] = {0};

static void read_axis_limit_switches(opcomms_intcomm_Axis axis, bool *out_lower, bool *out_upper) {
    *out_lower = false;
    *out_upper = false;

    if (axis == opcomms_intcomm_Axis_PAN) {
        *out_lower = !gpio_get(PAN_LOWER_LIMIT_PIN);
        *out_upper = !gpio_get(PAN_UPPER_LIMIT_PIN);
    }
#if TILT_AXIS_PRESENT
    if (axis == opcomms_intcomm_Axis_TILT) {
        *out_lower = !gpio_get(TILT_LOWER_LIMIT_PIN);
        *out_upper = !gpio_get(TILT_UPPER_LIMIT_PIN);
    }
#endif
}

static uint32_t axis_lower_bit(opcomms_intcomm_Axis axis) {
    if (axis == opcomms_intcomm_Axis_PAN) {
        return fault_bit_mask(opcomms_intcomm_FaultBit_PAN_LOWER_LIMIT);
    }
    if (axis == opcomms_intcomm_Axis_TILT) {
        return fault_bit_mask(opcomms_intcomm_FaultBit_TILT_LOWER_LIMIT);
    }
    return 0U;
}

static uint32_t axis_upper_bit(opcomms_intcomm_Axis axis) {
    if (axis == opcomms_intcomm_Axis_PAN) {
        return fault_bit_mask(opcomms_intcomm_FaultBit_PAN_UPPER_LIMIT);
    }
    if (axis == opcomms_intcomm_Axis_TILT) {
        return fault_bit_mask(opcomms_intcomm_FaultBit_TILT_UPPER_LIMIT);
    }
    return 0U;
}

/* Switches that may not be pressed while homing in this phase */
static uint32_t homing_forbidden_mask(opcomms_intcomm_HomingPhase phase,
                                      uint32_t lower_bit, uint32_t upper_bit) {
    switch (phase) {
        case opcomms_intcomm_HomingPhase_SEEK_LOWER:
        case opcomms_intcomm_HomingPhase_CLEAR_LOWER:
            return upper_bit;
        case opcomms_intcomm_HomingPhase_SEEK_UPPER:
        case opcomms_intcomm_HomingPhase_CLEAR_UPPER:
            return lower_bit;
        default:
            // Seeking the middle, done, or not driving (IDLE, FAILED): no switch
            // is expected, so either is a fault, as in FREE
            return lower_bit | upper_bit;
    }
}

/*
 * FREE: a pressed switch is a fault at once (it blocks arming and homing),
 * and clears only once released for LIMIT_RELEASE_DEBOUNCE_US, so a switch
 * bouncing as it opens doesn't flicker the fault on and off.
 */
static uint32_t free_fault_mask(limit_axis_state_t *st, opcomms_intcomm_Axis axis,
                                bool at_lower, bool at_upper, uint64_t now_us) {
    const uint32_t bits[2] = { axis_lower_bit(axis), axis_upper_bit(axis) };
    const bool pressed[2] = { at_lower, at_upper };

    for (int i = 0; i < 2; i++) {
        if (pressed[i]) {
            st->free_fault_mask |= bits[i];
            st->released_since_us[i] = 0;
        } else if (st->free_fault_mask & bits[i]) {
            if (st->released_since_us[i] == 0) {
                st->released_since_us[i] = now_us;
            } else if (now_us - st->released_since_us[i] >= LIMIT_RELEASE_DEBOUNCE_US) {
                st->free_fault_mask &= ~bits[i];
                st->released_since_us[i] = 0;
            }
        }
    }
    return st->free_fault_mask;
}

static uint32_t detect_new_limit_fault_mask(
    opcomms_intcomm_Axis axis,
    opcomms_intcomm_GimbalMode mode,
    opcomms_intcomm_HomingPhase homing_phase,
    bool at_lower,
    bool at_upper
) {
    uint32_t lower_bit = axis_lower_bit(axis);
    uint32_t upper_bit = axis_upper_bit(axis);
    uint32_t pressed = (at_lower ? lower_bit : 0U) | (at_upper ? upper_bit : 0U);

    // Both at once can only be a wiring or switch fault
    if (at_lower && at_upper) {
        return pressed;
    }

    if (mode == opcomms_intcomm_GimbalMode_ARMED) {
        return pressed;
    }

    if (mode == opcomms_intcomm_GimbalMode_HOMING) {
        return pressed & homing_forbidden_mask(homing_phase, lower_bit, upper_bit);
    }

    return 0U;
}

void limit_module_init(void) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        s_limit_state[i] = (limit_axis_state_t){0};
    }
}

void limit_module_fault_sent(opcomms_intcomm_Axis axis, const fault_event_t *evt) {
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || evt == NULL) {
        return;
    }
    s_limit_state[axis].sent_fault_mask = evt->fault_mask;
    s_limit_state[axis].unsent_raised = 0U;
}

limit_status_t limit_module_step(
    opcomms_intcomm_Axis axis,
    opcomms_intcomm_GimbalMode mode,
    opcomms_intcomm_HomingPhase homing_phase,
    uint64_t now_us
) {
    limit_status_t status = {0};
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE) {
        return status;
    }

    limit_axis_state_t *st = &s_limit_state[axis];
    read_axis_limit_switches(axis, &status.at_lower, &status.at_upper);

    uint32_t curr_fault_mask;
    if (mode == opcomms_intcomm_GimbalMode_FREE) {
        // The latch ends here, but a switch still pressed stays a fault
        st->fault_latched = false;
        st->latched_fault_mask = 0U;
        curr_fault_mask = free_fault_mask(st, axis, status.at_lower, status.at_upper, now_us);
    } else {
        st->free_fault_mask = 0U;
        st->released_since_us[0] = st->released_since_us[1] = 0;
        uint32_t triggered = detect_new_limit_fault_mask(
            axis, mode, homing_phase, status.at_lower, status.at_upper
        );
        if (triggered != 0U) {
            st->fault_latched = true;
            st->latched_fault_mask |= triggered;
        }
        curr_fault_mask = st->fault_latched ? st->latched_fault_mask : 0U;
    }

    status.fault_latched = st->fault_latched;
    status.fault_mask = curr_fault_mask;

    // Remember anything raised until it is queued, even if it clears first
    st->unsent_raised |= curr_fault_mask & ~st->sent_fault_mask;

    if (curr_fault_mask != st->sent_fault_mask || st->unsent_raised != 0U) {
        status.mask_changed = true;
        status.fault = (fault_event_t){
            .timestamp_us = now_us,
            .source       = FAULT_SOURCE_CONTROL,
            .axis         = axis,
            .fault_mask   = curr_fault_mask,
            .raised_fault_mask = st->unsent_raised,
        };
    }

    return status;
}
