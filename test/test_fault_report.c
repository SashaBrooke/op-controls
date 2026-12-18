#include "comms/fault_report.h"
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

void test_fault_report_roundtrip(void) {
    opcomms_intcomm_FaultReport report = {
        .active_faults = 1, .raised_faults = 3, .active_warnings = 4, .raised_warnings = 6,
    };
    wire_frame_t wire = {0};
    TEST_ASSERT_TRUE(fault_report_encode(&report, &wire));

    opcomms_intcomm_IntcommPacket rx = decode_wire(&wire);
    TEST_ASSERT_EQUAL(opcomms_intcomm_Stream_fault_report_tag, rx.payload.stream.which_data);
    const opcomms_intcomm_FaultReport *r = &rx.payload.stream.data.fault_report;
    TEST_ASSERT_EQUAL_HEX32(1, r->active_faults);
    TEST_ASSERT_EQUAL_HEX32(3, r->raised_faults);
    TEST_ASSERT_EQUAL_HEX32(4, r->active_warnings);
    TEST_ASSERT_EQUAL_HEX32(6, r->raised_warnings);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_fault_report_roundtrip);
    return UNITY_END();
}
