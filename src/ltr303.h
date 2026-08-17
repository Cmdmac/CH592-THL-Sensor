/********************************** (C) COPYRIGHT *******************************
 * File Name          : ltr303.h
 * Description        : LTR-303ALS-01 Ambient Light Sensor Driver
 * I2C Address        : 0x29 (ADDR=GND)
 *******************************************************************************/

#ifndef __LTR303_H__
#define __LTR303_H__

#include <stdint.h>
#include <stdbool.h>

/* LTR-303ALS-01 I2C 7-bit address (when ADDR pin = GND) */
#define LTR303_ADDR          0x29

/* Register addresses */
#define LTR303_REG_ALS_CONTR    0x80  /* Control register */
#define LTR303_REG_ALS_MEASRATE 0x85  /* Measurement rate / integration time */
#define LTR303_REG_PART_ID      0x86  /* Part ID */
#define LTR303_REG_MANUF_ID     0x87  /* Manufacturer ID */
#define LTR303_REG_ALS_DATA_CH1_0 0x88  /* CH1 data low */
#define LTR303_REG_ALS_DATA_CH1_1 0x89  /* CH1 data mid */
#define LTR303_REG_ALS_DATA_CH1_2 0x8A  /* CH1 data high (always 0) */
#define LTR303_REG_ALS_DATA_CH0_0 0x8C  /* CH0 data low */
#define LTR303_REG_ALS_DATA_CH0_1 0x8D  /* CH0 data mid */
#define LTR303_REG_ALS_DATA_CH0_2 0x8E  /* CH0 data high (always 0) */
#define LTR303_REG_ALS_STATUS   0x8F  /* Status register */

/* Control register bits */
#define LTR303_CONTR_BIT_SW_RESET (1 << 4)  /* Soft reset */
#define LTR303_CONTR_BIT_ALS_MODE (1 << 0)  /* ALS mode enable */

/* Gain settings (bits [2:1]) */
typedef enum {
    LTR303_GAIN_1X  = 0x00,
    LTR303_GAIN_2X  = 0x01,
    LTR303_GAIN_4X  = 0x02,
    LTR303_GAIN_8X  = 0x03,
} ltr303_gain_t;

/* Integration time (bits [7:4] of MEASRATE reg), in ms */
typedef enum {
    LTR303_INTEG_100MS = 0x00,  /* 100ms */
    LTR303_INTEG_50MS  = 0x03,  /* 50ms  */
    LTR303_INTEG_200MS = 0x08,  /* 200ms */
    LTR303_INTEG_400MS = 0x0C,  /* 400ms */
    LTR303_INTEG_150MS = 0x06,  /* 150ms */
    LTR303_INTEG_250MS = 0x09,  /* 250ms */
    LTR303_INTEG_300MS = 0x0A,  /* 300ms */
    LTR303_INTEG_350MS = 0x0B,  /* 350ms */
    LTR303_INTEG_500MS = 0x0D,  /* 500ms (recommended default) */
    LTR303_INTEG_600MS = 0x0E,  /* 600ms */
} ltr303_integration_t;

typedef struct {
    uint32_t ch0;         /* Channel 0 raw value (wide range) */
    uint32_t ch1;         /* Channel 1 raw value (IR) */
    float    lux;         /* Calculated lux */
    bool     valid;
} ltr303_data_t;

/**
 * @brief   Initialize LTR-303ALS-01 sensor.
 * @param   gain           ADC gain setting.
 * @param   integration    Integration time.
 * @return  0 on success, negative on error.
 */
int ltr303_init(ltr303_gain_t gain, ltr303_integration_t integration);

/**
 * @brief   Read ambient light data.
 * @param   data  Pointer to store result.
 * @return  0 on success, negative on error.
 */
int ltr303_read(ltr303_data_t *data);

#endif /* __LTR303_H__ */
