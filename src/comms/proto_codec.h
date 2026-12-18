/**
 * @file proto_codec.h
 * @brief Protobuf to wire frame, shared by every message type.
 *
 * Message contents are built elsewhere: commands and acks in command.c,
 * telemetry in stream.c, fault reports in fault_report.c.
 */

#ifndef PROTO_CODEC_H
#define PROTO_CODEC_H

#include <stdbool.h>
#include "intcomm.pb.h"
#include "comms/packet.h"

// Decode raw Protobuf bytes into an IntcommPacket (returns true only if it contains a Command)
bool proto_decode_command(const raw_pb_frame_t *raw_pb, opcomms_intcomm_Command *out_cmd);

// Encode any IntcommPacket into a COBS-framed wire packet ready for txQueue
bool proto_encode_packet(const opcomms_intcomm_IntcommPacket *pkt, wire_frame_t *out_wire);

#endif // PROTO_CODEC_H
