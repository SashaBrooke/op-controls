/**
 * @file motor_watchdog.h
 * @brief Stops the motors if the control task hangs or stops running.
 *
 * Two layers: a timer interrupt on core 0 zeroes PWM and raises
 * CONTROL_LOOP_STALL soon after the control task stops feeding, and the
 * hardware watchdog resets the chip if it stays stopped (including when
 * interrupts are disabled).
 */

#ifndef MOTOR_WATCHDOG_H
#define MOTOR_WATCHDOG_H

#include <stdbool.h>

#include "FreeRTOS.h"
#include "queue.h"

/** @brief Starts the PWM timer interrupt. Call on core 0 after GPIO setup. */
void motor_watchdog_start_timer(void);

/** @brief Sets the queue the interrupt reports stall faults to. */
void motor_watchdog_report_to(QueueHandle_t fault_queue);

/**
 * @brief `true` if this boot followed a hardware watchdog timeout. Call before
 *        motor_watchdog_enable_hardware().
 */
bool motor_watchdog_caused_reboot(void);

/** @brief Starts the hardware watchdog. Call once the control loop is ready. */
void motor_watchdog_enable_hardware(void);

/**
 * @brief Lengthens the hardware watchdog for a flash write, which pauses both
 *        cores, and stops that pause counting as a stall. Only use with the
 *        motors off.
 */
void motor_watchdog_begin_flash_write(void);

/** @brief Restores normal supervision. */
void motor_watchdog_end_flash_write(void);

/** @brief Call every control loop iteration. */
void motor_watchdog_feed(void);

/**
 * @brief `true` if a stall happened while driving. The control task must not
 *        drive until this clears, which it does once called in free mode.
 */
bool motor_watchdog_stall_latched(bool free_mode);

#endif // MOTOR_WATCHDOG_H
