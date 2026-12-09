/********************************** (C) COPYRIGHT *******************************
 * File Name          : aht30.h
 * Description        : AHT30 Temperature & Humidity Sensor Driver
 * I2C Address        : 0x38 (7-bit)
 *******************************************************************************/

#ifndef __AHT30_H__
#define __AHT30_H__

#include <stdint.h>
#include <stdbool.h>

/* AHT30 I2C 7-bit address */
#define AHT30_ADDR           0x38

/* AHT30 Commands */
#define AHT30_CMD_INIT       0xE1  /* Soft reset / re-initialize */
#define AHT30_CMD_TRIGGER    0xAC  /* Start measurement */
#define AHT30_CMD_CALIBRATE  0xBE /* Enable calibration command */
#define AHT30_CMD_RESET      0xBA /* Hard reset */

/* Measurement delay (ms) - max 80ms for AHT30 */
#define AHT30_MEAS_DELAY_MS  80

typedef struct {
    float temperature;   /* Celsius */
    float humidity;      /* %RH */
    uint8_t status;      /* 最后一次读到的状态字节（Bit7：1=忙/测量中，0=空闲数据可读；
                            Bit4:3 为 1 时表示已校准，典型空闲值 0x18）。★ 诊断用 */
    bool  valid;
} aht30_data_t;

/**
 * @brief   Initialize AHT30 sensor.
 * @return  0 on success, negative on error.
 */
int aht30_init(void);

/**
 * @brief   Trigger a new measurement and read result.
 * @param   data  Pointer to store result.
 * @return  0 on success, negative on error.
 */
int aht30_read(aht30_data_t *data);

#endif /* __AHT30_H__ */
