#include <stddef.h>
#include "pico/stdlib.h"

#include "controls/limit_module.h"
#include "hardware_configuration.h"

typedef struct {
    bool     fault_latched;
    uint32_t latched_mask;
    uint32_t prev_mask;
} limit_axis_state_t;

static limit_axis_state_t s_limit_state[GIMBAL_AXIS_COUNT] = {0};

static void read_axis_limit_switches(gimbal_axis_e axis, bool *out_lower, bool *out_upper) {
    *out_lower = false;
    *out_upper = false;

    if (axis == GIMBAL_AXIS_PAN) {
        *out_lower = !gpio_get(PAN_LOWER_LIMIT_PIN);
        *out_upper = !gpio_get(PAN_UPPER_LIMIT_PIN);
    }
}

static uint32_t axis_lower_bit(gimbal_axis_e axis) {
    if (axis == GIMBAL_AXIS_PAN) {
        return (uint32_t)FAULT_BIT_PAN_LOWER_LIMIT;
    }
    if (axis == GIMBAL_AXIS_TILT) {
        return (uint32_t)FAULT_BIT_TILT_LOWER_LIMIT;
    }
    return 0U;
}

static uint32_t axis_upper_bit(gimbal_axis_e axis) {
    if (axis == GIMBAL_AXIS_PAN) {
        return (uint32_t)FAULT_BIT_PAN_UPPER_LIMIT;
    }
    if (axis == GIMBAL_AXIS_TILT) {
        return (uint32_t)FAULT_BIT_TILT_UPPER_LIMIT;
    }
    return 0U;
}

static uint32_t detect_new_limit_fault_mask(
    gimbal_axis_e axis,
    gimbal_mode_e mode,
    homing_phase_e homing_phase,
    bool at_lower,
    bool at_upper
) {
    uint32_t mask = 0U;
    uint32_t lower_bit = axis_lower_bit(axis);
    uint32_t upper_bit = axis_upper_bit(axis);

    if (mode == GIMBAL_MODE_ARMED) {
        if (at_lower) {
            mask |= lower_bit;
        }
        if (at_upper) {
            mask |= upper_bit;
        }
    } else if (mode == GIMBAL_MODE_HOMING) {
        if (homing_phase == HOMING_PHASE_SEEK_LOWER && at_upper) {
            mask |= upper_bit;
        } else if (homing_phase == HOMING_PHASE_SEEK_UPPER && at_lower) {
            mask |= lower_bit;
        }
    }

    return mask;
}

void limit_module_init(void) {
    for (size_t i = 0; i < GIMBAL_AXIS_COUNT; i++) {
        s_limit_state[i] = (limit_axis_state_t){
            .fault_latched = false,
            .latched_mask = 0U,
            .prev_mask = 0U,
        };
    }
}

limit_status_t limit_module_step(
    gimbal_axis_e axis,
    gimbal_mode_e mode,
    homing_phase_e homing_phase,
    uint64_t now_us
) {
    limit_status_t status = {0};
    if (axis >= GIMBAL_AXIS_COUNT) {
        return status;
    }

    limit_axis_state_t *st = &s_limit_state[axis];
    read_axis_limit_switches(axis, &status.at_lower, &status.at_upper);

    if (mode == GIMBAL_MODE_FREE) {
        st->fault_latched = false;
        st->latched_mask = 0U;
    } else {
        uint32_t triggered = detect_new_limit_fault_mask(
            axis, mode, homing_phase, status.at_lower, status.at_upper
        );
        if (triggered != 0U) {
            st->fault_latched = true;
            st->latched_mask |= triggered;
        }
    }

    uint32_t curr_mask = st->fault_latched ? st->latched_mask : 0U;

    status.fault_latched = st->fault_latched;
    status.active_mask = curr_mask;

    if (curr_mask != st->prev_mask) {
        st->prev_mask = curr_mask;
        status.mask_changed = true;
        status.fault = (fault_event_t){
            .timestamp_us    = now_us,
            .source          = FAULT_SOURCE_CONTROL,
            .active_mask     = curr_mask,
            .severity        = fault_severity_from_mask(curr_mask),
            .requires_disarm = fault_mask_has_faults(curr_mask),
        };
    }

    return status;
}
