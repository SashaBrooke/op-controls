/**
 * @file heartbeat.h
 * @brief Detects a counter that has stopped advancing.
 */

#ifndef HEARTBEAT_H
#define HEARTBEAT_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    bool     started;
    uint32_t last_count;
    uint64_t last_change_us;
} heartbeat_t;

/** @brief `true` once `count` has not changed for longer than `timeout_us`. */
static inline bool heartbeat_is_stale(heartbeat_t *hb, uint32_t count,
                                      uint64_t now_us, uint64_t timeout_us) {
    if (!hb->started || count != hb->last_count) {
        hb->started = true;
        hb->last_count = count;
        hb->last_change_us = now_us;
        return false;
    }
    return (now_us - hb->last_change_us) > timeout_us;
}

#endif // HEARTBEAT_H
