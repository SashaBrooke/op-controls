#include "comms/fault_report.h"
#include "comms/proto_codec.h"

bool fault_report_encode(const opcomms_intcomm_FaultReport *report, wire_frame_t *out_wire) {
    opcomms_intcomm_IntcommPacket pkt = opcomms_intcomm_IntcommPacket_init_zero;
    pkt.which_payload = opcomms_intcomm_IntcommPacket_stream_tag;
    pkt.payload.stream.which_data = opcomms_intcomm_Stream_fault_report_tag;
    pkt.payload.stream.data.fault_report = *report;
    return proto_encode_packet(&pkt, out_wire);
}
