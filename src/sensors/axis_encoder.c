#include "sensors/axis_encoder.h"
#include "sensors/as5600.h"
#include "utils/rotary_utils.h"

float axis_counts_per_turn(opcomms_intcomm_Axis axis) {
    switch (axis) {
        case opcomms_intcomm_Axis_PAN:
        case opcomms_intcomm_Axis_TILT:  // Also an AS5600
            return (float)AS5600_ANGULAR_RESOLUTION;
        default:
            return 0.0f;
    }
}

float axis_raw_to_degrees(opcomms_intcomm_Axis axis, float raw) {
    float counts = axis_counts_per_turn(axis);
    return (counts > 0.0f) ? raw * (MAX_DEGREES / counts) : 0.0f;
}

float axis_degrees_to_raw(opcomms_intcomm_Axis axis, float degrees) {
    return degrees * (axis_counts_per_turn(axis) / MAX_DEGREES);
}

float axis_angle_to_degrees(opcomms_intcomm_Axis axis, float raw) {
    return (raw < 0.0f) ? raw : axis_raw_to_degrees(axis, raw);
}
