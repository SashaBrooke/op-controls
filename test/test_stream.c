#include "comms/stream.h"
#include "unity.h"
#include "comms/packet.h"
#include "pb_decode.h"

void setUp(void) {}
void tearDown(void) {}

/* Unframes and decodes what was encoded, as the host would */
static opcomms_intcomm_IntcommPacket decode_wire(const wire_frame_t *wire) {
    raw_pb_frame_t raw = {0};
    TEST_ASSERT_TRUE(packet_unframe(wire->data, wire->len - 1, &raw));

    opcomms_intcomm_IntcommPacket rx = opcomms_intcomm_IntcommPacket_init_zero;
    pb_istream_t istream = pb_istream_from_buffer(raw.data, raw.len);
    TEST_ASSERT_TRUE(pb_decode(&istream, opcomms_intcomm_IntcommPacket_fields, &rx));
    TEST_ASSERT_EQUAL(opcomms_intcomm_IntcommPacket_stream_tag, rx.which_payload);
    return rx;
}

static const axis_control_output_t OUT = {
    .measured_raw     = 1024.0f,  // 90 deg
    .setpoint_raw     = 2048.0f,  // 180 deg
    .setpoint_vel_raw = 512.0f,   // 45 deg/s
    .motor_pwm        = 310,
    .motor_dir        = opcomms_intcomm_MotorDirection_CCW,
    .p_term = 4.0f, .i_term = 1.0f, .d_term = 0.25f,
    .pid_output = 5.25f, .feedforward = 2.0f, .total_output = 7.25f,
};

void test_axis_info_in_degrees(void) {
    wire_frame_t wire = {0};
    TEST_ASSERT_TRUE(stream_encode_axis_info(opcomms_intcomm_Axis_TILT, &OUT, &wire));

    opcomms_intcomm_IntcommPacket rx = decode_wire(&wire);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Stream_axis_info_tag, rx.payload.stream.which_data);
    const opcomms_intcomm_AxisInfo *a = &rx.payload.stream.data.axis_info;
    TEST_ASSERT_EQUAL(opcomms_intcomm_Axis_TILT, a->axis);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f, a->angle_deg);
    TEST_ASSERT_EQUAL(opcomms_intcomm_MotorDirection_CCW, a->motor_dir);
    TEST_ASSERT_EQUAL_UINT32(310, a->motor_pwm);
}

void test_pid_info_reports_before_and_after_feedforward(void) {
    wire_frame_t wire = {0};
    TEST_ASSERT_TRUE(stream_encode_pid_info(opcomms_intcomm_Axis_PAN, &OUT, &wire));

    opcomms_intcomm_IntcommPacket rx = decode_wire(&wire);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Stream_pid_info_tag, rx.payload.stream.which_data);
    const opcomms_intcomm_PidInfo *p = &rx.payload.stream.data.pid_info;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, p->setpoint);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f,  p->measured);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 45.0f,  p->setpoint_velocity);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.0f,   p->p_term);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f,   p->i_term);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.25f,  p->d_term);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.25f,  p->output);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f,   p->feedforward);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.25f,  p->total_output);
}

void test_pid_info_passes_an_unset_setpoint_through(void) {
    axis_control_output_t out = OUT;
    out.setpoint_raw = GIMBAL_DEFAULT_UNSET_ROM;
    wire_frame_t wire = {0};
    TEST_ASSERT_TRUE(stream_encode_pid_info(opcomms_intcomm_Axis_PAN, &out, &wire));

    opcomms_intcomm_IntcommPacket rx = decode_wire(&wire);
    TEST_ASSERT_EQUAL_FLOAT((float)GIMBAL_DEFAULT_UNSET_ROM, rx.payload.stream.data.pid_info.setpoint);
}

void test_gimbal_status_has_every_axis_phase(void) {
    const opcomms_intcomm_HomingPhase phases[_opcomms_intcomm_Axis_ARRAYSIZE] = {
        [opcomms_intcomm_Axis_PAN]  = opcomms_intcomm_HomingPhase_SEEK_UPPER,
        [opcomms_intcomm_Axis_TILT] = opcomms_intcomm_HomingPhase_FAILED,
    };
    wire_frame_t wire = {0};
    TEST_ASSERT_TRUE(stream_encode_gimbal_status(opcomms_intcomm_GimbalMode_HOMING, phases, &wire));

    opcomms_intcomm_IntcommPacket rx = decode_wire(&wire);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Stream_gimbal_status_tag, rx.payload.stream.which_data);
    const opcomms_intcomm_GimbalStatus *g = &rx.payload.stream.data.gimbal_status;
    TEST_ASSERT_EQUAL(opcomms_intcomm_GimbalMode_HOMING, g->mode);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_SEEK_UPPER, g->pan_homing_phase);
    TEST_ASSERT_EQUAL(opcomms_intcomm_HomingPhase_FAILED, g->tilt_homing_phase);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_axis_info_in_degrees);
    RUN_TEST(test_pid_info_reports_before_and_after_feedforward);
    RUN_TEST(test_pid_info_passes_an_unset_setpoint_through);
    RUN_TEST(test_gimbal_status_has_every_axis_phase);
    return UNITY_END();
}
