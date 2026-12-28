/**
 * @file homing_module.h
 * @brief Finds an axis's limit switches and sets its limits from them.
 *
 * Phases: seek lower, clear lower, seek upper, clear upper, seek middle, done.
 * Seeking an unknown switch runs at a fixed speed (reached with limited
 * acceleration). Once both switches are known the axis moves to the middle on
 * a trapezoidal profile. A switch trip stops it at once, rather than ramping
 * down past the switch: the axis is held at the angle where the switch tripped
 * (drive on) for stop_hold_us, then moves off it. A failed run turns the drive
 * off.
 *
 * At the end each axis holds its final position (drive on) and reports
 * `ready` once settled. It only moves to DONE when every homing axis is ready
 * at once (homing_module_finish()), and keeps holding until FREE.
 *
 * A full turn while seeking the lower switch means the axis is continuous
 * (no switches). It stops, settles and finishes with continuous limits.
 *
 * Runs in the control task: no locks, no blocking. Phase changes and the
 * result go out as `homing_event_t`, offered until sent.
 */

#ifndef HOMING_MODULE_H
#define HOMING_MODULE_H

#include <stdint.h>
#include <stdbool.h>

#include "controls/control_types.h"
#include "health/health_types.h"

/** Distances in raw units, speeds in raw units / sec */
typedef struct {
    float    full_turn;            /**< Raw units in one turn */
    float    seek_vel;             /**< Default speed while seeking or clearing a switch */
    float    accel;                /**< Default acceleration for every homing move */
    float    max_lead;             /**< Furthest the target may lead the measured position */
    float    max_clear_dist;       /**< Furthest to travel before a pressed switch releases */
    float    soft_limit_offset;    /**< Soft limits sit this far inside the switches */
    float    min_rom;              /**< Least distance allowed between the switches */
    float    full_turn_margin;     /**< Travel past a full turn before calling it continuous */
    float    settle_tol;           /**< Within this of the final target counts as settled */
    uint64_t settle_time_us;       /**< Settled for this long before finishing */
    uint64_t stop_hold_us;         /**< Holds the trip angle this long after a switch trips */
    uint64_t release_debounce_us;  /**< A switch counts as released after this long */
    uint64_t timeout_us;           /**< A run that takes longer fails */
} homing_params_t;

typedef struct {
    opcomms_intcomm_GimbalMode mode;
    uint32_t                   seq;           /**< A new value starts a run (in HOMING mode) */
    bool                       fault_active;  /**< Drive stays off while set */
    bool                       at_lower;
    bool                       at_upper;
    float                      measured_raw;
    float                      dt_sec;
    uint64_t                   now_us;
    float                      seek_vel;      /**< Tuned speed; used from the start of a run if > 0 */
    float                      accel;         /**< Tuned acceleration; likewise */
} homing_input_t;

typedef struct {
    float                       target_raw;
    float                       velocity_raw;    /**< Planned velocity (raw units / sec), for feedforward */
    bool                        drive_enabled;
    opcomms_intcomm_HomingPhase phase;
    bool                        ready;           /**< Settled at the end: call homing_module_finish() once every axis is */
    bool                        event_pending;   /**< Queue `event`, then call homing_module_event_sent() */
    homing_event_t              event;
    bool                        warning_changed; /**< Queue `warning`, then call homing_module_warning_sent() */
    fault_event_t               warning;
} homing_output_t;

/**
 * @brief Resets one axis and sets its params. An axis without params (or with
 *        `full_turn` 0) fails any run straight away, without driving.
 */
void homing_module_init(opcomms_intcomm_Axis axis, const homing_params_t *params);

/**
 * @brief The phase homing_module_step() will start from this cycle, so limit
 *        checks made before it can use the right phase (a run starting or
 *        aborting changes it).
 */
opcomms_intcomm_HomingPhase homing_module_phase(opcomms_intcomm_Axis axis,
                                                opcomms_intcomm_GimbalMode mode,
                                                uint32_t seq);

/**
 * @brief Steps one axis. Call every cycle in every mode: leaving HOMING part
 *        way through a run aborts it (phase back to IDLE). DONE and FAILED are
 *        kept until the next run starts.
 */
homing_output_t homing_module_step(opcomms_intcomm_Axis axis, const homing_input_t *in);

/**
 * @brief Moves a ready axis to DONE (it keeps holding its final position until
 *        the gimbal goes FREE). Call for every homing axis in the same cycle,
 *        once all of them report `ready`, so they finish together.
 * @return `true` if the axis was ready and is now DONE.
 */
bool homing_module_finish(opcomms_intcomm_Axis axis);

/** @brief Call once a step's event has been queued. */
void homing_module_event_sent(opcomms_intcomm_Axis axis, const homing_event_t *evt);

/** @brief Call once a step's warning event has been queued. */
void homing_module_warning_sent(opcomms_intcomm_Axis axis, const fault_event_t *evt);

#endif // HOMING_MODULE_H
