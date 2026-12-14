/**
 * @file health_monitor.h
 * @brief Single owner of the active warning/fault state.
 *
 * Modules report through the fault queue and only the health manager task
 * records events. The active masks can be read from any task on either core.
 */

#ifndef HEALTH_MONITOR_H
#define HEALTH_MONITOR_H

#include <stdint.h>
#include <stdbool.h>

#include "health/health_types.h"

/** @brief Clears all recorded state. */
void health_monitor_reset(void);

/**
 * @brief Records the masks carried by an event, replacing what its source and
 *        axis reported before. Health manager task only.
 */
void health_monitor_record(const fault_event_t *evt);

/** @brief `true` if the event requires a disarm (any fault active or raised). */
bool health_monitor_should_disarm(const fault_event_t *evt);

/** @brief Warnings currently active across all sources and axes. */
uint32_t health_monitor_get_active_warnings(void);

/** @brief Faults currently active across all sources and axes. */
uint32_t health_monitor_get_active_faults(void);

/**
 * @brief Fills the current and raised masks. Health manager task only.
 *
 * @return `true` if a report is due: something changed, or the report period
 *         has passed since the last one.
 */
bool health_monitor_get_report(opcomms_intcomm_FaultReport *report, uint32_t now_ms);

/** @brief Call once the report is queued for TX. Health manager task only. */
void health_monitor_report_sent(uint32_t now_ms);

/** @brief Advances the health manager heartbeat. Health manager task only. */
void health_monitor_beat(void);

/** @brief Read by the control task to check the health manager is running. */
uint32_t health_monitor_get_heartbeat(void);

#endif // HEALTH_MONITOR_H
