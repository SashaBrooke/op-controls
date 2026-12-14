#include "health/stall_detection.h"
#include "software_configuration.h"

static void build_event(stall_detector_t *det, stall_status_t *status, fault_source_e source,
                        uint32_t curr_mask, uint64_t now_us) {
    det->unsent_raised |= curr_mask & ~det->sent_fault_mask;
    status->fault_mask = curr_mask;

    if (curr_mask != det->sent_fault_mask || det->unsent_raised != 0U) {
        status->mask_changed = true;
        status->fault = (fault_event_t){
            .timestamp_us      = now_us,
            .source            = source,
            .axis              = opcomms_intcomm_Axis_PAN, // Not axis specific
            .fault_mask        = curr_mask,
            .raised_fault_mask = det->unsent_raised,
        };
    }
}

stall_status_t control_stall_step(stall_detector_t *det, uint32_t progress, uint64_t now_us) {
    stall_status_t status = {0};
    status.stalled = heartbeat_is_stale(&det->heartbeat, progress, now_us,
                                        CONTROL_STALL_TIMEOUT_US);

    uint32_t curr_mask = status.stalled
        ? fault_bit_mask(opcomms_intcomm_FaultBit_CONTROL_LOOP_STALL)
        : 0U;
    build_event(det, &status, FAULT_SOURCE_RTOS_CONTROL, curr_mask, now_us);
    return status;
}

void control_stall_report_missed(stall_detector_t *det) {
    det->unsent_raised |= fault_bit_mask(opcomms_intcomm_FaultBit_CONTROL_LOOP_STALL);
}

bool control_stall_was_missed(uint64_t gap_us, bool paused_for_flash, bool already_seen) {
    return gap_us > CONTROL_STALL_TIMEOUT_US && !paused_for_flash && !already_seen;
}

stall_status_t health_stall_step(stall_detector_t *det, opcomms_intcomm_GimbalMode mode,
                                 uint32_t heartbeat, uint64_t now_us) {
    stall_status_t status = {0};
    status.stalled = heartbeat_is_stale(&det->heartbeat, heartbeat, now_us,
                                        HEALTH_HEARTBEAT_TIMEOUT_US);
    if (mode == opcomms_intcomm_GimbalMode_FREE) {
        det->latched = false;
    } else if (status.stalled) {
        det->latched = true;
    }

    uint32_t curr_mask = det->latched
        ? fault_bit_mask(opcomms_intcomm_FaultBit_HEALTH_MANAGER_STALL)
        : 0U;
    build_event(det, &status, FAULT_SOURCE_RTOS_HEALTH, curr_mask, now_us);
    return status;
}

void stall_fault_sent(stall_detector_t *det, const fault_event_t *evt) {
    det->sent_fault_mask = evt->fault_mask;
    det->unsent_raised = 0U;
}
