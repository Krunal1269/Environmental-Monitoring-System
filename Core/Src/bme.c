/*
 * bme.c
 *
 *  Created on: 3 Jul 2026
 *      Author: HP
 */


#include "bme.h"

#define I2C_TIMEOUT 100U   /* ms */

/* ---- low level I2C helpers ------------------------------------------------ */

static bme280_status_t rd(bme280_t *d, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (HAL_I2C_Mem_Read(d->hi2c, d->addr, reg, I2C_MEMADD_SIZE_8BIT,
                         buf, len, I2C_TIMEOUT) != HAL_OK)
        return BME280_E_COMM;
    return BME280_OK;
}

static bme280_status_t wr(bme280_t *d, uint8_t reg, uint8_t val)
{
    if (HAL_I2C_Mem_Write(d->hi2c, d->addr, reg, I2C_MEMADD_SIZE_8BIT,
                          &val, 1, I2C_TIMEOUT) != HAL_OK)
        return BME280_E_COMM;
    return BME280_OK;
}

/* ---- calibration read ----------------------------------------------------- */

static bme280_status_t read_calib(bme280_t *d)
{
    uint8_t b[26];   /* 0x88..0xA1 : temperature, pressure, H1 */
    uint8_t c[7];    /* 0xE1..0xE7 : H2..H6                    */
    bme280_calib_t *k = &d->calib;

    if (rd(d, BME280_REG_CALIB00, b, sizeof b) != BME280_OK) return BME280_E_COMM;

    k->T1 = (uint16_t)(b[0]  | (b[1]  << 8));
    k->T2 = (int16_t) (b[2]  | (b[3]  << 8));
    k->T3 = (int16_t) (b[4]  | (b[5]  << 8));
    k->P1 = (uint16_t)(b[6]  | (b[7]  << 8));
    k->P2 = (int16_t) (b[8]  | (b[9]  << 8));
    k->P3 = (int16_t) (b[10] | (b[11] << 8));
    k->P4 = (int16_t) (b[12] | (b[13] << 8));
    k->P5 = (int16_t) (b[14] | (b[15] << 8));
    k->P6 = (int16_t) (b[16] | (b[17] << 8));
    k->P7 = (int16_t) (b[18] | (b[19] << 8));
    k->P8 = (int16_t) (b[20] | (b[21] << 8));
    k->P9 = (int16_t) (b[22] | (b[23] << 8));
    /* b[24] = 0xA0 reserved */

    if (!d->has_hum) return BME280_OK;   /* BMP280 has no humidity calibration */

    k->H1 = b[25];
    if (rd(d, BME280_REG_CALIB26, c, sizeof c) != BME280_OK) return BME280_E_COMM;
    k->H2 = (int16_t)(c[0] | (c[1] << 8));
    k->H3 = c[2];
    /* H4 and H5 are signed 12-bit values packed across c[3],c[4],c[5].
     * Cast the high byte to int8_t so its sign bit (bit 11 of the 12-bit
     * value) is correctly extended before shifting. */
    k->H4 = (int16_t)(((int8_t)c[3] << 4) | (c[4] & 0x0F));
    k->H5 = (int16_t)(((int8_t)c[5] << 4) | (c[4] >> 4));
    k->H6 = (int8_t)c[6];

    return BME280_OK;
}

/* ---- Bosch fixed-point compensation (BME280 datasheet, Appendix A) -------- */

static int32_t compensate_T(bme280_t *d, int32_t adc_T)
{
    bme280_calib_t *k = &d->calib;
    int32_t v1, v2;
    v1 = ((((adc_T >> 3) - ((int32_t)k->T1 << 1))) * ((int32_t)k->T2)) >> 11;
    v2 = (((((adc_T >> 4) - ((int32_t)k->T1)) *
            ((adc_T >> 4) - ((int32_t)k->T1))) >> 12) * ((int32_t)k->T3)) >> 14;
    d->t_fine = v1 + v2;
    return (d->t_fine * 5 + 128) >> 8;          /* 0.01 degC */
}

static uint32_t compensate_P(bme280_t *d, int32_t adc_P)
{
    bme280_calib_t *k = &d->calib;
    int64_t v1, v2, p;
    v1 = (int64_t)d->t_fine - 128000;
    v2 = v1 * v1 * (int64_t)k->P6;
    v2 = v2 + ((v1 * (int64_t)k->P5) << 17);
    v2 = v2 + (((int64_t)k->P4) << 35);
    v1 = ((v1 * v1 * (int64_t)k->P3) >> 8) + ((v1 * (int64_t)k->P2) << 12);
    v1 = (((((int64_t)1) << 47) + v1)) * ((int64_t)k->P1) >> 33;
    if (v1 == 0) return 0;                       /* avoid div-by-zero */
    p = 1048576 - adc_P;
    p = (((p << 31) - v2) * 3125) / v1;
    v1 = (((int64_t)k->P9) * (p >> 13) * (p >> 13)) >> 25;
    v2 = (((int64_t)k->P8) * p) >> 19;
    p = ((p + v1 + v2) >> 8) + (((int64_t)k->P7) << 4);
    return (uint32_t)(p >> 8);                   /* Pa */
}

static uint32_t compensate_H(bme280_t *d, int32_t adc_H)
{
    bme280_calib_t *k = &d->calib;
    int32_t v;
    v = d->t_fine - 76800;
    v = ((((adc_H << 14) - (((int32_t)k->H4) << 20) - (((int32_t)k->H5) * v)) +
          16384) >> 15) *
        (((((((v * ((int32_t)k->H6)) >> 10) *
             (((v * ((int32_t)k->H3)) >> 11) + 32768)) >> 10) + 2097152) *
           ((int32_t)k->H2) + 8192) >> 14);
    v = v - (((((v >> 15) * (v >> 15)) >> 7) * ((int32_t)k->H1)) >> 4);
    v = (v < 0) ? 0 : v;
    v = (v > 419430400) ? 419430400 : v;
    return (uint32_t)(v >> 12);                  /* Q22.10 %RH (1/1024) */
}

/* ---- public API ----------------------------------------------------------- */

bme280_status_t bme280_init(bme280_t *dev)
{
    uint8_t id = 0, st;
    bme280_status_t s;

    if (rd(dev, BME280_REG_ID, &id, 1) != BME280_OK) return BME280_E_COMM;
    dev->chip_id = id;
    if (id == BME280_CHIP_ID) {
        dev->has_hum = 1;
    } else if (id == BMP280_CHIP_ID || id == 0x56 || id == 0x57) {
        dev->has_hum = 0;                            /* BMP280: no humidity */
    } else {
        return BME280_E_CHIPID;
    }

    if (wr(dev, BME280_REG_RESET, BME280_RESET_WORD) != BME280_OK) return BME280_E_COMM;
    HAL_Delay(5);
    /* wait until NVM calibration data has been copied (im_update bit clears) */
    for (int i = 0; i < 100; i++) {
        if (rd(dev, BME280_REG_STATUS, &st, 1) != BME280_OK) return BME280_E_COMM;
        if (!(st & 0x01)) break;
        HAL_Delay(2);
    }

    if ((s = read_calib(dev)) != BME280_OK) return s;

    /* IMPORTANT: ctrl_hum must be written *before* ctrl_meas to take effect.
     * (BMP280 has no humidity register, so skip it there.) */
    if (dev->has_hum &&
        wr(dev, BME280_REG_CTRL_HUM,  0x01) != BME280_OK) return BME280_E_COMM; /* hum x1 */
    if (wr(dev, BME280_REG_CONFIG,    0xA0) != BME280_OK) return BME280_E_COMM; /* tsb 1s, filter off */
    if (wr(dev, BME280_REG_CTRL_MEAS, 0x27) != BME280_OK) return BME280_E_COMM; /* T x1, P x1, normal */

    return BME280_OK;
}

bme280_status_t bme280_read(bme280_t *dev, bme280_data_t *out)
{
    uint8_t d[8];
    uint16_t n = dev->has_hum ? 8 : 6;    /* BMP280 has no humidity data bytes */
    if (rd(dev, BME280_REG_PRESS_MSB, d, n) != BME280_OK) return BME280_E_COMM;

    int32_t adc_P = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
    int32_t adc_T = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);

    out->temperature = compensate_T(dev, adc_T);  /* sets t_fine, do this first */
    out->pressure    = compensate_P(dev, adc_P);

    if (dev->has_hum) {
        int32_t adc_H = ((int32_t)d[6] << 8) | (int32_t)d[7];
        out->humidity = compensate_H(dev, adc_H);
    } else {
        out->humidity = 0;                /* no humidity sensor on this chip */
    }
    return BME280_OK;
}
