/**
 * @file stream.h
 * @brief Telemetry stream messages: built from internal state (raw counts)
 *        and encoded in protocol units (degrees).
 *
 * Gated by the stream toggles and rate (StreamCommand). Fault reports are
 * also Stream payloads on the wire, but are sent by the health manager
 * regardless of streaming: see fault_report.h.
 */

#ifndef COMMS_STREAM_H
#define COMMS_STREAM_H

#include <stdbool.h>

#include "intcomm.pb.h"
#include "comms/packet.h"
#include "controls/control_types.h"

/** @brief AxisInfo: angle, motor direction and PWM. */
bool stream_encode_axis_info(opcomms_intcomm_Axis axis, const axis_control_output_t *out,
                             wire_frame_t *out_wire);

/** @brief PidInfo: setpoint, PID terms, and output before and after feedforward. */
bool stream_encode_pid_info(opcomms_intcomm_Axis axis, const axis_control_output_t *out,
                            wire_frame_t *out_wire);

/** @brief GimbalStatus: mode and every axis's homing phase. */
bool stream_encode_gimbal_status(opcomms_intcomm_GimbalMode mode,
                                 const opcomms_intcomm_HomingPhase phases[_opcomms_intcomm_Axis_ARRAYSIZE],
                                 wire_frame_t *out_wire);

#endif // COMMS_STREAM_H
