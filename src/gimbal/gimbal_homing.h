/**
 * @file gimbal_homing.h
 * @brief Starts homing runs and applies the control task's homing reports to
 *        the gimbal state.
 */

#ifndef GIMBAL_HOMING_H
#define GIMBAL_HOMING_H

#include <stdbool.h>

#include "gimbal/gimbal_state.h"
#include "controls/control_types.h"

typedef enum {
    GIMBAL_HOMING_STARTED,
    GIMBAL_HOMING_ALREADY_ACTIVE,  /**< A run is in progress */
    GIMBAL_HOMING_NOT_FREE,        /**< Armed: free the gimbal first */
} gimbal_homing_start_e;

/**
 * @brief Clears every axis's limits and starts a new homing run (all present
 *        axes at once). Only from FREE.
 */
gimbal_homing_start_e gimbal_homing_start(gimbal_state_t *state);

/** Results held until every present axis is done. Owned by the state sync task */
typedef struct {
    uint32_t        seq;
    bool            done[_opcomms_intcomm_Axis_ARRAYSIZE];
    homing_result_t results[_opcomms_intcomm_Axis_ARRAYSIZE];
} gimbal_homing_run_t;

typedef struct {
    bool publish;         /**< Mode, limits or setpoints changed: republish the control mailbox */
    bool status_changed;  /**< Mode or a homing phase changed */
} gimbal_homing_apply_t;

/**
 * @brief Records a homing event. Events from an earlier run, or for an axis
 *        that is not present, are ignored.
 *
 * Limits are applied only when every present axis is DONE, all in this one
 * call: no axis (and no single limit) is ever set without the rest. The
 * gimbal then returns to FREE. Any axis FAILED returns it to FREE with no
 * limits set, which aborts the other axes.
 */
gimbal_homing_apply_t gimbal_homing_apply_event(gimbal_state_t *state,
                                                gimbal_homing_run_t *run,
                                                const homing_event_t *evt);

#endif // GIMBAL_HOMING_H
