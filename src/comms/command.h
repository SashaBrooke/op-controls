#ifndef COMMS_COMMAND_H
#define COMMS_COMMAND_H

#include <stdbool.h>

#include "intcomm.pb.h"
#include "comms/packet.h"
#include "gimbal/gimbal.h"

void command_dispatch(const opcomms_intcomm_Command *cmd,
                      gimbal_t *gimbal,
                      opcomms_intcomm_Ack *ack_out);

/** @brief Encodes the Ack from command_dispatch() for txQueue. */
bool command_encode_ack(const opcomms_intcomm_Ack *ack, wire_frame_t *out_wire);

#endif // COMMS_COMMAND_H
