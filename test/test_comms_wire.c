#include <string.h>
#include "unity.h"
#include "pb_encode.h"
#include "pb_decode.h"
#include "intcomm.pb.h"
#include "comms/packet.h"
#include "comms/proto_codec.h"
#include "comms/command.h"

static gimbal_t gimbal;

void setUp(void) {
    gimbal = (gimbal_t){0};
    setup_gimbal_state(&gimbal.state);
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].lower_limit = 0.0f;
    gimbal.state.axes[opcomms_intcomm_Axis_PAN].upper_limit = 4095.0f;
}

void tearDown(void) {}

void test_wire_roundtrip_command_to_ack_and_crc_rejection(void) {
    // 1. Build a host IntcommPacket containing SetpointCommand(180.0 deg)
    opcomms_intcomm_IntcommPacket host_pkt = opcomms_intcomm_IntcommPacket_init_zero;
    host_pkt.which_payload = opcomms_intcomm_IntcommPacket_command_tag;
    host_pkt.payload.command.packet_id = 42;
    host_pkt.payload.command.which_cmd = opcomms_intcomm_Command_setpoint_command_tag;
    host_pkt.payload.command.cmd.setpoint_command.axis = opcomms_intcomm_Axis_PAN;
    host_pkt.payload.command.cmd.setpoint_command.setpoint = 180.0f;

    uint8_t pb_in[MAX_PB_PAYLOAD_SIZE];
    pb_ostream_t ostream = pb_ostream_from_buffer(pb_in, sizeof(pb_in));
    TEST_ASSERT_TRUE(pb_encode(&ostream, opcomms_intcomm_IntcommPacket_fields, &host_pkt));

    // 2. Frame with big-endian CRC-16 + COBS + 0x00 delimiter
    wire_frame_t wire_in = {0};
    TEST_ASSERT_TRUE(packet_frame(pb_in, ostream.bytes_written, &wire_in));
    TEST_ASSERT_EQUAL_UINT8(0x00, wire_in.data[wire_in.len - 1]);

    // 3. Unframe (without the trailing delimiter) -> decode -> dispatch -> encode Ack
    raw_pb_frame_t decoded_pb = {0};
    TEST_ASSERT_TRUE(packet_unframe(wire_in.data, wire_in.len - 1, &decoded_pb));

    opcomms_intcomm_Command cmd;
    TEST_ASSERT_TRUE(proto_decode_command(&decoded_pb, &cmd));
    TEST_ASSERT_EQUAL_UINT32(42, cmd.packet_id);

    opcomms_intcomm_Ack ack;
    command_dispatch(&cmd, &gimbal, &ack);
    TEST_ASSERT_EQUAL(opcomms_intcomm_AckCode_OK, ack.code);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2048.0f, gimbal.state.axes[opcomms_intcomm_Axis_PAN].position_setpoint);

    wire_frame_t wire_out = {0};
    TEST_ASSERT_TRUE(command_encode_ack(&ack, &wire_out));
    TEST_ASSERT_GREATER_THAN(3, wire_out.len);

    // 4. Corrupt one payload byte in wire_in and verify CRC rejection
    wire_frame_t corrupted = wire_in;
    corrupted.data[1] ^= 0x55;
    if (corrupted.data[1] == 0x00) corrupted.data[1] = 0x01; // Keep the COBS structure intact
    TEST_ASSERT_FALSE(packet_unframe(corrupted.data, corrupted.len - 1, &decoded_pb));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_wire_roundtrip_command_to_ack_and_crc_rejection);
    return UNITY_END();
}
