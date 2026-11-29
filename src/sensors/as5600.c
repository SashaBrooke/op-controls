/**
 * @file as5600.c
 * @brief Source file for the AS5600 magnetic rotary encoder library module.
 */

#include <stdint.h>
#include <stdbool.h>

#include "pico/stdlib.h"
#include "hardware/i2c.h"

#include "as5600.h"
#include "hardware_configuration.h"

// Address
const uint8_t  AS5600_DEFAULT_I2C_ADDR     = 0x36;

//  Directions
const uint8_t  AS5600_CLOCK_WISE           = 0;  //  LOW
const uint8_t  AS5600_COUNTERCLOCK_WISE    = 1;  //  HIGH

//  Resolution
const uint16_t AS5600_ANGULAR_RESOLUTION   = 4096;  // 12-bit
const uint16_t AS5600_RAW_ANGLE_MIN        = 0;
const uint16_t AS5600_RAW_ANGLE_MAX        = 4095;

//  OUTPUT REGISTERS
const uint8_t  AS5600_RAW_ANGLE_REG        = 0x0C;  // + 0x0D

//  STATUS REGISTERS
const uint8_t  AS5600_STATUS_REG           = 0x0B;
const uint8_t  AS5600_AGC_REG              = 0x1A;

//  STATUS BITS
const uint8_t  AS5600_MAGNET_DETECTED      = 0x20;
const uint8_t  AS5600_MAGNET_TOO_WEAK      = 0x10;
const uint8_t  AS5600_MAGNET_TOO_STRONG    = 0x08;

/* Set up AS5600 encoder */
as5600_t as5600_setup(i2c_inst_t *i2c, uint8_t dir_pin, uint8_t direction) {
    as5600_t encoder = {
        .initialised = true,
        .i2c = i2c,
        .dir_pin = dir_pin,
        .offset = 0
    };

    gpio_init(dir_pin);
    gpio_set_dir(dir_pin, GPIO_OUT);
    gpio_put(dir_pin, direction);

    return encoder;
}

/* Check if the encoder is connected (reachable) */
bool as5600_is_connected(volatile as5600_t *enc) {
    if (enc == NULL || !enc->initialised) {
        return false;
    }
    uint8_t dummy = 0;
    int result = i2c_read_timeout_us(enc->i2c, AS5600_DEFAULT_I2C_ADDR, &dummy, 1, false, I2C_TIMEOUT_US);
    return result == 1;
}

/* Read the encoder status register */
int16_t as5600_read_status(volatile as5600_t *enc) {
    if (enc == NULL) return AS5600_ERR_NULL_PTR;
    if (!enc->initialised) return AS5600_ERR_UNINIT;

    uint8_t statusReg = AS5600_STATUS_REG;
    uint8_t magnetStatus = 0;

    if (i2c_write_timeout_us(enc->i2c, AS5600_DEFAULT_I2C_ADDR, &statusReg, 1, true, I2C_TIMEOUT_US) != 1) {
        return AS5600_ERR_I2C_WRITE;
    }
    if (i2c_read_timeout_us(enc->i2c, AS5600_DEFAULT_I2C_ADDR, &magnetStatus, 1, false, I2C_TIMEOUT_US) != 1) {
        return AS5600_ERR_I2C_READ;
    }
    return (int16_t)magnetStatus;
}

/* Check if the encoder magnet is detected */
bool as5600_magnet_detected(volatile as5600_t *enc) {
    int16_t status = as5600_read_status(enc);
    if (status < 0) return false;
    return ((status & AS5600_MAGNET_DETECTED) != 0);
}

/* Check if the encoder magnet is too weak */
bool as5600_magnet_too_weak(volatile as5600_t *enc) {
    int16_t status = as5600_read_status(enc);
    if (status < 0) return false;
    return ((status & AS5600_MAGNET_TOO_WEAK) != 0);
}

/* Check if the encoder magnet is too strong */
bool as5600_magnet_too_strong(volatile as5600_t *enc) {
    int16_t status = as5600_read_status(enc);
    if (status < 0) return false;
    return ((status & AS5600_MAGNET_TOO_STRONG) != 0);
}

/* Check if the encoder magnet is within the optimal range */
bool as5600_magnet_good(volatile as5600_t *enc) {
    int16_t status = as5600_read_status(enc);
    if (status < 0) return false;
    return ((status & AS5600_MAGNET_DETECTED) != 0) &&
           ((status & AS5600_MAGNET_TOO_WEAK) == 0) &&
           ((status & AS5600_MAGNET_TOO_STRONG) == 0);
}

/* Read the encoder AGC register */
int16_t as5600_read_agc(volatile as5600_t *enc) {
    if (enc == NULL) return AS5600_ERR_NULL_PTR;
    if (!enc->initialised) return AS5600_ERR_UNINIT;

    uint8_t agcReg = AS5600_AGC_REG;
    uint8_t agcValue = 0;

    if (i2c_write_timeout_us(enc->i2c, AS5600_DEFAULT_I2C_ADDR, &agcReg, 1, true, I2C_TIMEOUT_US) != 1) {
        return AS5600_ERR_I2C_WRITE;
    }
    if (i2c_read_timeout_us(enc->i2c, AS5600_DEFAULT_I2C_ADDR, &agcValue, 1, false, I2C_TIMEOUT_US) != 1) {
        return AS5600_ERR_I2C_READ;
    }
    return (int16_t)agcValue;
}

/* Read the encoder raw angle */
int32_t as5600_get_raw_angle(volatile as5600_t *enc) {
    if (enc == NULL) return AS5600_ERR_NULL_PTR;
    if (!enc->initialised) return AS5600_ERR_UNINIT;

    uint8_t rawAngleReg = AS5600_RAW_ANGLE_REG;
    uint8_t rawAngle[2] = {0};

    if (i2c_write_timeout_us(enc->i2c, AS5600_DEFAULT_I2C_ADDR, &rawAngleReg, 1, true, I2C_TIMEOUT_US) != 1) {
        return AS5600_ERR_I2C_WRITE;
    }
    if (i2c_read_timeout_us(enc->i2c, AS5600_DEFAULT_I2C_ADDR, rawAngle, 2, false, I2C_TIMEOUT_US) != 2) {
        return AS5600_ERR_I2C_READ;
    }

    // Shift the lower 4 bits from the high byte and combine with the 8 bits from the low byte
    return (int32_t)(((rawAngle[0] & 0x0F) << 8) | rawAngle[1]);
}
