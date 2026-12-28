/**
 * @file hardware_configuration.h
 * @brief Defines hardware configuration used for the gimbal control system board.
 * 
 * This configuration currently describes the use of a Raspberry Pi Pico (RP2040).
 */

#ifndef HARDWARE_CONFIGURATION_H
#define HARDWARE_CONFIGURATION_H

#include <stdbool.h>

// I2C details
#define I2C_SPEED_KHZ            400000 // 400 kHz
#define I2C_TIMEOUT_US           200    // 200 us

/*
 * Tilt is not fitted yet. Everything that differs for a pan-only gimbal is
 * behind this flag: grep TILT_AXIS_PRESENT. To go dual-axis, assign the tilt
 * pins below, then delete the flag and each `#if !TILT_AXIS_PRESENT` block.
 * (Tests build both ways, overriding it.)
 */
#ifndef TILT_AXIS_PRESENT
#define TILT_AXIS_PRESENT        0
#endif

// Pan hardware
#define PAN_I2C_PORT             i2c0
#define PAN_I2C_SDA_PIN          4
#define PAN_I2C_SCL_PIN          5
#define PAN_ENC_DIR_PIN          3
#define PAN_PWM_PIN              6
#define PAN_MOTOR_DIR_PIN        8
#define PAN_LOWER_LIMIT_PIN      15
#define PAN_UPPER_LIMIT_PIN      14

// Tilt hardware. Not assigned yet: define these before enabling tilt
//   TILT_I2C_PORT, TILT_I2C_SDA_PIN, TILT_I2C_SCL_PIN (own bus: AS5600s share an address)
//   TILT_ENC_DIR_PIN, TILT_PWM_PIN, TILT_MOTOR_DIR_PIN
//   TILT_LOWER_LIMIT_PIN, TILT_UPPER_LIMIT_PIN
#if TILT_AXIS_PRESENT && !defined(TILT_PWM_PIN)
#error "Tilt pins are not assigned: define the TILT_* pins in hardware_configuration.h"
#endif

// Debug outputs (all driven low at boot)
#define ERROR_DEBUG_PIN          16  // High after a stack overflow: stays high if core 0 hung, a ~100 ms pulse then reboot if core 1
#define FAULT_DEBUG_PIN          17  // High while any fault is active (health manager, updated every 10 ms)
#define CONTROLS_DEBUG_PIN       18  // High while the control loop body runs (the sync task also pulses it each 1 ms)
#define USB_MNT_DEBUG_PIN        19  // High while the PC has the board enumerated (mounted)
#define USB_LINK_DEBUG_PIN       20  // High while a host has the port open (DTR set): the link the firmware relies on
#define COMMS_DEBUG_PIN          21  // High while sending to the host

// PWM settings
#define PWM_TOP_REG              100
#define PWM_CLK_DIVIDER          125.0f

/**
 * @brief Configures GPIO pins and peripherals for I2C, PWM, and debugging.
 */
void setup_gpio();

/**
 * @brief Zeroes all motor PWM. Safe to call from an interrupt.
 */
void disable_motor_outputs(void);

#endif // HARDWARE_CONFIGURATION_H