#include <stddef.h>
#include "pico/stdlib.h"

#include "controls/limit_module.h"
#include "hardware_configuration.h"

typedef struct {
    bool     fault_latched;
    uint32_t latched_fault_mask;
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

static uint32_t detect_new_limit_fault_mask(
    opcomms_intcomm_Axis axis,
    opcomms_intcomm_GimbalMode mode,
    opcomms_intcomm_HomingPhase homing_phase,
    bool at_lower,
    bool at_upper
) {
    uint32_t mask = 0U;
    uint32_t lower_bit = axis_lower_bit(axis);
    uint32_t upper_bit = axis_upper_bit(axis);

    if (mode == opcomms_intcomm_GimbalMode_ARMED) {
        if (at_lower) {
            mask |= lower_bit;
        }
        if (at_upper) {
            mask |= upper_bit;
        }
    } else if (mode == opcomms_intcomm_GimbalMode_HOMING) {
        if (homing_phase == opcomms_intcomm_HomingPhase_SEEK_LOWER && at_upper) {
            mask |= upper_bit;
        } else if (homing_phase == opcomms_intcomm_HomingPhase_SEEK_UPPER && at_lower) {
            mask |= lower_bit;
        }
    }

    return mask;
}

void limit_module_init(void) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        s_limit_state[i] = (limit_axis_state_t){
            .fault_latched = false,
            .latched_fault_mask = 0U,
            .sent_fault_mask = 0U,
            .unsent_raised = 0U,
        };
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

    if (mode == opcomms_intcomm_GimbalMode_FREE) {
        st->fault_latched = false;
        st->latched_fault_mask = 0U;
    } else {
        uint32_t triggered = detect_new_limit_fault_mask(
            axis, mode, homing_phase, status.at_lower, status.at_upper
        );
        if (triggered != 0U) {
            st->fault_latched = true;
            st->latched_fault_mask |= triggered;
        }
    }

    uint32_t curr_fault_mask = st->fault_latched ? st->latched_fault_mask : 0U;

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
