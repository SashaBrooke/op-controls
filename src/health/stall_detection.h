/**
 * @file stall_detection.h
 * @brief All stall rules in one place.
 *
 * Each detector runs on the other core from the thing it watches:
 *  - control loop: stepped by the motor watchdog interrupt on core 0
 *  - health manager: stepped by the control task on core 1
 * Nothing here blocks.
 */

#ifndef STALL_DETECTION_H
#define STALL_DETECTION_H

#include <stdint.h>
#include <stdbool.h>

#include "health/health_types.h"
#include "health/heartbeat.h"

typedef struct {
    heartbeat_t heartbeat;
    bool        latched;
    uint32_t    sent_fault_mask;
    uint32_t    unsent_raised;
} stall_detector_t;

typedef struct {
    bool          stalled;
    bool          mask_changed;
    uint32_t      fault_mask;
    fault_event_t fault;
} stall_status_t;

/**
 * @brief Control loop stall, in any gimbal mode. Clears when progress resumes.
 *
 * @param progress Must change whenever the control loop is making progress.
 */
stall_status_t control_stall_step(stall_detector_t *det, uint32_t progress, uint64_t now_us);

/** @brief Reports a stall that ended before control_stall_step() could see it. */
void control_stall_report_missed(stall_detector_t *det);

/**
 * @brief Whether the control loop, on resuming, should report its own gap.
 */
bool control_stall_was_missed(uint64_t gap_us, bool paused_for_flash, bool already_seen);

/**
 * @brief Health manager stall. Latches outside free mode and clears in free
 *        mode, like the limit faults.
 */
stall_status_t health_stall_step(stall_detector_t *det, opcomms_intcomm_GimbalMode mode,
                                 uint32_t heartbeat, uint64_t now_us);

/** @brief Call once a step's fault event has been queued. */
void stall_fault_sent(stall_detector_t *det, const fault_event_t *evt);

#endif // STALL_DETECTION_H
