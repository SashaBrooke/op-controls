/**
 * @file axis_encoder.h
 * @brief Each axis's encoder scale: raw counts per turn, and conversions
 *        between raw counts and degrees.
 *
 * Positions and limits are kept in raw counts internally and converted to
 * degrees only at the protocol boundary.
 */

#ifndef AXIS_ENCODER_H
#define AXIS_ENCODER_H

#include "intcomm.pb.h"

/** @brief Raw counts in one full turn: where raw angles wrap back to zero. 0 if unknown. */
float axis_counts_per_turn(opcomms_intcomm_Axis axis);

float axis_raw_to_degrees(opcomms_intcomm_Axis axis, float raw);
float axis_degrees_to_raw(opcomms_intcomm_Axis axis, float degrees);

/**
 * @brief Like axis_raw_to_degrees(), but passes the negative markers
 *        (GIMBAL_DEFAULT_UNSET_ROM, GIMBAL_360_ROM) through unchanged.
 *        For setpoints and limits.
 */
float axis_angle_to_degrees(opcomms_intcomm_Axis axis, float raw);

#endif // AXIS_ENCODER_H
