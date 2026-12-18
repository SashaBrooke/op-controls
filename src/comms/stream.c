#include "comms/stream.h"
#include "comms/proto_codec.h"
#include "sensors/axis_encoder.h"

static opcomms_intcomm_IntcommPacket stream_packet(pb_size_t which_data) {
    opcomms_intcomm_IntcommPacket pkt = opcomms_intcomm_IntcommPacket_init_zero;
    pkt.which_payload = opcomms_intcomm_IntcommPacket_stream_tag;
    pkt.payload.stream.which_data = which_data;
    return pkt;
}

bool stream_encode_axis_info(opcomms_intcomm_Axis axis, const axis_control_output_t *out,
                             wire_frame_t *out_wire) {
    opcomms_intcomm_IntcommPacket pkt = stream_packet(opcomms_intcomm_Stream_axis_info_tag);
    pkt.payload.stream.data.axis_info = (opcomms_intcomm_AxisInfo){
        .axis      = axis,
        .angle_deg = axis_raw_to_degrees(axis, out->measured_raw),
        .motor_dir = out->motor_dir,
        .motor_pwm = out->motor_pwm,
    };
    return proto_encode_packet(&pkt, out_wire);
}

bool stream_encode_pid_info(opcomms_intcomm_Axis axis, const axis_control_output_t *out,
                            wire_frame_t *out_wire) {
    opcomms_intcomm_IntcommPacket pkt = stream_packet(opcomms_intcomm_Stream_pid_info_tag);
    pkt.payload.stream.data.pid_info = (opcomms_intcomm_PidInfo){
        .axis              = axis,
        .setpoint          = axis_angle_to_degrees(axis, out->setpoint_raw),
        .measured          = axis_raw_to_degrees(axis, out->measured_raw),
        .p_term            = out->p_term,
        .i_term            = out->i_term,
        .d_term            = out->d_term,
        .output            = out->pid_output,
        .feedforward       = out->feedforward,
        .total_output      = out->total_output,
        .setpoint_velocity = axis_raw_to_degrees(axis, out->setpoint_vel_raw),
    };
    return proto_encode_packet(&pkt, out_wire);
}

bool stream_encode_gimbal_status(opcomms_intcomm_GimbalMode mode,
                                 const opcomms_intcomm_HomingPhase phases[_opcomms_intcomm_Axis_ARRAYSIZE],
                                 wire_frame_t *out_wire) {
    opcomms_intcomm_IntcommPacket pkt = stream_packet(opcomms_intcomm_Stream_gimbal_status_tag);
    pkt.payload.stream.data.gimbal_status = (opcomms_intcomm_GimbalStatus){
        .mode              = mode,
        .pan_homing_phase  = phases[opcomms_intcomm_Axis_PAN],
        .tilt_homing_phase = phases[opcomms_intcomm_Axis_TILT],
    };
    return proto_encode_packet(&pkt, out_wire);
}
