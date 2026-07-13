/*
 * bme.h
 *
 *  Created on: 3 Jul 2026
 *      Author: HP
 */

#ifndef INC_BME_H_
#define INC_BME_H_

#include <stdint.h>
#include "stm32f4xx_hal.h"   /* for I2C_HandleTypeDef / HAL_StatusTypeDef */

/* --- 7-bit I2C address (shifted left by 1 for HAL) -------------------------
 * SDO -> GND  => 0x76   (most breakout boards default to this)
 * SDO -> VDD  => 0x77
 */
#define BME280_ADDR_LOW    (0x76 << 1)
#define BME280_ADDR_HIGH   (0x77 << 1)

#define BME280_CHIP_ID     0x60   /* BME280 value read from register 0xD0 */
#define BMP280_CHIP_ID     0x58   // BMP280: T + P only

/* --- Register map ---------------------------------------------------------- */
#define BME280_REG_ID        0xD0
#define BME280_REG_RESET     0xE0
#define BME280_REG_CTRL_HUM  0xF2
#define BME280_REG_STATUS    0xF3
#define BME280_REG_CTRL_MEAS 0xF4
#define BME280_REG_CONFIG    0xF5
#define BME280_REG_PRESS_MSB 0xF7   /* burst 0xF7..0xFE = 8 data bytes        */
#define BME280_REG_CALIB00   0x88   /* 0x88..0xA1 = 26 calib bytes (T,P,H1)   */
#define BME280_REG_CALIB26   0xE1   /* 0xE1..0xE7 = 7  calib bytes (H2..H6)   */

#define BME280_RESET_WORD    0xB6

typedef enum {
    BME280_OK = 0,
    BME280_E_COMM,     /* I2C transfer failed                    */
    BME280_E_CHIPID    /* wrong / missing chip id (not a BME280) */
} bme280_status_t;

/* Factory calibration coefficients (read from the chip at init). */
typedef struct {
    uint16_t T1; int16_t T2, T3;
    uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
    uint8_t  H1; int16_t H2; uint8_t H3; int16_t H4, H5; int8_t H6;
} bme280_calib_t;

/* Device handle. */
typedef struct {
    I2C_HandleTypeDef *hi2c;   /* I2C peripheral handle              */
    uint8_t            addr;    /* 8-bit address (BME280_ADDR_LOW/HIGH)*/
    bme280_calib_t     calib;
    int32_t            t_fine;  /* shared between T / P / H compensation */
    uint8_t            chip_id; /* set by bme280_init(): 0x60=BME280, 0x58=BMP280 */
    uint8_t            has_hum; /* 1 if the chip has a humidity sensor (BME280)   */
} bme280_t;

/* Compensated reading. Integer units chosen to avoid float math:
 *   temperature : hundredths of degC   (2345 = 23.45 degC)
 *   pressure    : Pa                    (101325 = 1013.25 hPa)
 *   humidity    : 1/1024 %RH (Q22.10)   (48128 = 47.00 %RH)
 */
typedef struct {
    int32_t  temperature;
    uint32_t pressure;
    uint32_t humidity;
} bme280_data_t;

/**
 * @brief  Verify the chip, soft-reset it, read calibration and start NORMAL mode.
 * @param  dev   handle (its hi2c and addr fields must be set before calling)
 * @return BME280_OK on success
 */
bme280_status_t bme280_init(bme280_t *dev);

/**
 * @brief  Read one set of compensated values.
 */
bme280_status_t bme280_read(bme280_t *dev, bme280_data_t *out);

#endif /* INC_BME_H_ */
