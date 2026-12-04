#include <stddef.h>
#include "controls/sensor_module.h"
#include "sensors/as5600.h"

typedef struct {
    float    last_valid_raw;
    bool     has_valid_sample;
    uint32_t prev_mask;
} sensor_axis_state_t;

static sensor_axis_state_t s_sensor_state[GIMBAL_AXIS_COUNT] = {0};

static bool read_encoder_sample(
    gimbal_axis_e axis,
    gimbal_t *gimbal,
    int32_t *out_raw_angle,
    bool *out_read_ok
) {
    *out_read_ok = false;
    *out_raw_angle = 0;

    if (axis == GIMBAL_AXIS_PAN) {
        int32_t raw = as5600_get_raw_angle(&gimbal->engine.pan_encoder);
        if (raw < 0) {
            return false;
        }
        *out_raw_angle = raw;
        *out_read_ok = true;
        return true;
    }

    return true;
}

static uint32_t build_encoder_mask(gimbal_axis_e axis, bool read_ok) {
    uint32_t curr_mask = 0U;

    if (!read_ok) {
        if (axis == GIMBAL_AXIS_PAN) {
            curr_mask |= (uint32_t)FAULT_BIT_PAN_ENCODER_FAIL;
        } else if (axis == GIMBAL_AXIS_TILT) {
            curr_mask |= (uint32_t)FAULT_BIT_TILT_ENCODER_FAIL;
        }
    }

    return curr_mask;
}

void sensor_module_init(void) {
    for (size_t i = 0; i < GIMBAL_AXIS_COUNT; i++) {
        s_sensor_state[i] = (sensor_axis_state_t){
            .last_valid_raw = 0.0f,
            .has_valid_sample = false,
            .prev_mask = 0U,
        };
    }
}

sensor_reading_t sensor_module_step(
    gimbal_axis_e axis,
    gimbal_t *gimbal,
    uint64_t now_us
) {
    sensor_reading_t out = {0};
    if (axis >= GIMBAL_AXIS_COUNT || gimbal == NULL) {
        return out;
    }

    sensor_axis_state_t *st = &s_sensor_state[axis];
    int32_t raw_angle = 0;
    bool read_ok = false;

    read_encoder_sample(axis, gimbal, &raw_angle, &read_ok);

    if (read_ok) {
        st->last_valid_raw = (float)raw_angle;
        st->has_valid_sample = true;
    }

    out.raw_angle = st->last_valid_raw;

    uint32_t curr_mask = build_encoder_mask(axis, read_ok);
    out.active_mask = curr_mask;
    out.healthy = !fault_mask_has_faults(curr_mask);

    if (curr_mask != st->prev_mask) {
        st->prev_mask = curr_mask;
        out.mask_changed = true;
        out.fault = (fault_event_t){
            .timestamp_us    = now_us,
            .source          = FAULT_SOURCE_ENCODER,
            .active_mask     = curr_mask,
            .severity        = fault_severity_from_mask(curr_mask),
            .requires_disarm = fault_mask_has_faults(curr_mask),
        };
    }

    return out;
}
