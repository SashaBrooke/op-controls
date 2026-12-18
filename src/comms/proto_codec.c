#include "comms/proto_codec.h"
#include "pb_encode.h"
#include "pb_decode.h"

_Static_assert(opcomms_intcomm_IntcommPacket_size <= MAX_PB_PAYLOAD_SIZE,
               "Largest protobuf message no longer fits MAX_PB_PAYLOAD_SIZE");

bool proto_encode_packet(const opcomms_intcomm_IntcommPacket *pkt, wire_frame_t *out_wire) {
    uint8_t pb_buf[MAX_PB_PAYLOAD_SIZE];
    pb_ostream_t stream = pb_ostream_from_buffer(pb_buf, sizeof(pb_buf));

    if (!pb_encode(&stream, opcomms_intcomm_IntcommPacket_fields, pkt)) {
        return false;
    }
    return packet_frame(pb_buf, stream.bytes_written, out_wire);
}

bool proto_decode_command(const raw_pb_frame_t *raw_pb, opcomms_intcomm_Command *out_cmd) {
    opcomms_intcomm_IntcommPacket pkt = opcomms_intcomm_IntcommPacket_init_zero;
    pb_istream_t stream = pb_istream_from_buffer(raw_pb->data, raw_pb->len);

    if (!pb_decode(&stream, opcomms_intcomm_IntcommPacket_fields, &pkt)) {
        return false;
    }
    if (pkt.which_payload != opcomms_intcomm_IntcommPacket_command_tag) {
        return false;
    }

    *out_cmd = pkt.payload.command;
    return true;
}
