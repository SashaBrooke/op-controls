/**
 * @file fault_report.h
 * @brief FaultReport messages.
 *
 * A Stream payload on the wire, but not telemetry: the health manager sends
 * it on every change and at a fixed rate, whatever the stream settings. Its
 * contents (active and raised masks) come from health_monitor_get_report().
 */

#ifndef COMMS_FAULT_REPORT_H
#define COMMS_FAULT_REPORT_H

#include <stdbool.h>

#include "intcomm.pb.h"
#include "comms/packet.h"

bool fault_report_encode(const opcomms_intcomm_FaultReport *report, wire_frame_t *out_wire);

#endif // COMMS_FAULT_REPORT_H
