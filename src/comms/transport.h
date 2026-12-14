/**
 * @file transport.h
 * @brief Byte link to the host. The only interface the comms tasks use.
 *
 * Each transport (USB CDC today) implements every function here in its own
 * file, and CMake builds exactly one of them. Framing, protobuf and link
 * supervision sit above this and do not change when the transport does.
 */

#ifndef COMMS_TRANSPORT_H
#define COMMS_TRANSPORT_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/** @brief Starts the transport. Call once, from the comms service task. */
void comms_transport_init(void);

/** @brief Runs the transport's background work. Returns within `timeout_ms`. */
void comms_transport_service(uint32_t timeout_ms);

/**
 * @brief `true` while a host is connected and listening, so a sent frame can
 *        reach it. `false` before comms_transport_init().
 */
bool comms_transport_is_up(void);

/**
 * @brief Blocks until received data may be available, or `timeout_ms` passes.
 *        Only one task may call this.
 */
void comms_transport_wait_rx(uint32_t timeout_ms);

/** @brief Copies up to `len` received bytes into `buf`. Never blocks. */
size_t comms_transport_read(uint8_t *buf, size_t len);

/**
 * @brief Sends a whole frame. Blocks for a bounded time.
 * @return `false` if the link is down or the frame could not all be sent.
 */
bool comms_transport_send(const uint8_t *data, size_t len);

#endif // COMMS_TRANSPORT_H
