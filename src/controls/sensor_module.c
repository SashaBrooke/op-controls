#include <stddef.h>
#include "controls/sensor_module.h"
#include "sensors/as5600.h"
#include "hardware_configuration.h"

typedef struct {
    float    last_valid_raw;
    bool     has_valid_sample;
    uint32_t sent_fault_mask;
    uint32_t unsent_raised;
} sensor_axis_state_t;

static sensor_axis_state_t s_sensor_state[_opcomms_intcomm_Axis_ARRAYSIZE] = {0};

static volatile as5600_t *axis_encoder(opcomms_intcomm_Axis axis, gimbal_t *gimbal) {
    switch (axis) {
        case opcomms_intcomm_Axis_PAN:  return &gimbal->engine.pan_encoder;
        case opcomms_intcomm_Axis_TILT: return &gimbal->engine.tilt_encoder;
        default:                        return NULL;
    }
}

static void read_encoder_sample(
    opcomms_intcomm_Axis axis,
    gimbal_t *gimbal,
    int32_t *out_raw_angle,
    bool *out_read_ok
) {
    *out_read_ok = false;
    *out_raw_angle = 0;

    volatile as5600_t *enc = axis_encoder(axis, gimbal);
    if (enc == NULL) {
        return;
    }
    int32_t raw = as5600_get_raw_angle(enc);
    if (raw >= 0) {
        *out_raw_angle = raw;
        *out_read_ok = true;
    }
}

static uint32_t build_encoder_fault_mask(opcomms_intcomm_Axis axis, bool read_ok) {
    uint32_t curr_fault_mask = 0U;

    if (!read_ok) {
        if (axis == opcomms_intcomm_Axis_PAN) {
            curr_fault_mask |= fault_bit_mask(opcomms_intcomm_FaultBit_PAN_ENCODER_FAIL);
        } else if (axis == opcomms_intcomm_Axis_TILT) {
            curr_fault_mask |= fault_bit_mask(opcomms_intcomm_FaultBit_TILT_ENCODER_FAIL);
        }
    }

    return curr_fault_mask;
}

void sensor_module_init(void) {
    for (size_t i = 0; i < _opcomms_intcomm_Axis_ARRAYSIZE; i++) {
        s_sensor_state[i] = (sensor_axis_state_t){
            .last_valid_raw = 0.0f,
            .has_valid_sample = false,
            .sent_fault_mask = 0U,
            .unsent_raised = 0U,
        };
    }
}

void sensor_module_fault_sent(opcomms_intcomm_Axis axis, const fault_event_t *evt) {
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || evt == NULL) {
        return;
    }
    s_sensor_state[axis].sent_fault_mask = evt->fault_mask;
    s_sensor_state[axis].unsent_raised = 0U;
}

sensor_reading_t sensor_module_step(
    opcomms_intcomm_Axis axis,
    gimbal_t *gimbal,
    uint64_t now_us
) {
    sensor_reading_t out = {0};
    if (axis >= _opcomms_intcomm_Axis_ARRAYSIZE || gimbal == NULL) {
        return out;
    }

    sensor_axis_state_t *st = &s_sensor_state[axis];
    int32_t raw_angle = 0;
    bool read_ok = false;

#if !TILT_AXIS_PRESENT
    // No tilt encoder to read, and nothing to report
    if (axis == opcomms_intcomm_Axis_TILT) {
        return out;
    }
#endif

    read_encoder_sample(axis, gimbal, &raw_angle, &read_ok);

    if (read_ok) {
        st->last_valid_raw = (float)raw_angle;
        st->has_valid_sample = true;
    }

    out.raw_angle = st->last_valid_raw;

    uint32_t curr_fault_mask = build_encoder_fault_mask(axis, read_ok);
    out.fault_mask = curr_fault_mask;
    out.healthy = (curr_fault_mask == 0U);

    // Remember anything raised until it is queued, even if it clears first
    st->unsent_raised |= curr_fault_mask & ~st->sent_fault_mask;

    if (curr_fault_mask != st->sent_fault_mask || st->unsent_raised != 0U) {
        out.mask_changed = true;
        out.fault = (fault_event_t){
            .timestamp_us = now_us,
            .source       = FAULT_SOURCE_ENCODER,
            .axis         = axis,
            .fault_mask   = curr_fault_mask,
            .raised_fault_mask = st->unsent_raised,
        };
    }

    return out;
}
