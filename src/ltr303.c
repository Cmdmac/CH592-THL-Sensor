/********************************** (C) COPYRIGHT *******************************
 * File Name          : ltr303.c
 * Description        : LTR-303ALS-01 Ambient Light Sensor Driver
 *******************************************************************************/

#include "ltr303.h"
#include "app_i2c.h"
#include "CH59x_common.h"

/* Current configuration (saved for lux calculation) */
static ltr303_gain_t       ltr303_current_gain       = LTR303_GAIN_1X;
static ltr303_integration_t ltr303_current_integration = LTR303_INTEG_100MS;

/**
 * @brief   Read a single register.
 */
static int ltr303_read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_read_from(LTR303_ADDR, val, 1, true, 200);
}

/**
 * @brief   Write a single register.
 */
static int ltr303_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_write_to(LTR303_ADDR, buf, 2, true, true);
}

int ltr303_init(ltr303_gain_t gain, ltr303_integration_t integration)
{
    int ret;

    /* Save config for lux calculation later */
    ltr303_current_gain       = gain;
    ltr303_current_integration = integration;

    /* Step 1: Soft reset via control register bit4 */
    ret = ltr303_write_reg(LTR303_REG_ALS_CONTR, LTR303_CONTR_BIT_SW_RESET);
    if (ret != 0) {
        return ret;
    }
    DelayMs(10);

    /* Step 2: Set measurement rate / integration time (register 0x85) */
    ret = ltr303_write_reg(LTR303_REG_ALS_MEASRATE,
                           (uint8_t)(integration & 0x0F));
    if (ret != 0) {
        return ret;
    }

    /* Step 3: Enable ALS mode with selected gain (register 0x80)
     *         bits[2:1] = gain, bit[0] = enable ALS mode */
    ret = ltr303_write_reg(LTR303_REG_ALS_CONTR,
                           ((uint8_t)(gain & 0x03) << 1) | LTR303_CONTR_BIT_ALS_MODE);
    if (ret != 0) {
        return ret;
    }

    /* Wait for first measurement (depends on integration time) */
    switch (integration) {
        case LTR303_INTEG_50MS:  DelayMs(60);  break;
        case LTR303_INTEG_100MS: DelayMs(110); break;
        case LTR303_INTEG_150MS: DelayMs(160); break;
        case LTR303_INTEG_200MS: DelayMs(210); break;
        case LTR303_INTEG_250MS: DelayMs(260); break;
        case LTR303_INTEG_300MS: DelayMs(310); break;
        case LTR303_INTEG_350MS: DelayMs(360); break;
        case LTR303_INTEG_400MS: DelayMs(410); break;
        case LTR303_INTEG_500MS: DelayMs(510); break;
        case LTR303_INTEG_600MS: DelayMs(610); break;
        default:                 DelayMs(110); break;
    }

    return 0;
}

int ltr303_read(ltr303_data_t *data)
{
    uint8_t status;
    uint8_t buf_ch1[3], buf_ch0[3];
    int ret;
    float gain_val, integ_ms;

    if (!data) {
        return -1;
    }

    data->valid = false;

    /* Check if new data is available (status reg bit0) */
    ret = i2c_read_from(LTR303_ADDR, &status, 1, true, 200);
    if (ret < 1) {
        return -2;
    }

    /* Bit3 = data invalid (overflow), Bit0 = new data available */
    if (status & 0x08) {
        return -3;  /* Sensor overflow/saturation */
    }

    /* Read CH1 data (registers 0x88-0x8A, but only low+mid are meaningful) */
    {
        uint8_t cmd = LTR303_REG_ALS_DATA_CH1_0;
        ret = i2c_write_to(LTR303_ADDR, &cmd, 1, false, false);
        if (ret == 0) {
            ret = i2c_read_from(LTR303_ADDR, buf_ch1, 3, true, 200);
        }
    }
    if (ret < 3) {
        return -4;
    }

    /* Read CH0 data (registers 0x8C-0x8E) */
    {
        uint8_t cmd = LTR303_REG_ALS_DATA_CH0_0;
        ret = i2c_write_to(LTR303_ADDR, &cmd, 1, false, false);
        if (ret == 0) {
            ret = i2c_read_from(LTR303_ADDR, buf_ch0, 3, true, 200);
        }
    }
    if (ret < 3) {
        return -5;
    }

    /* Assemble 16-bit values (low byte first, high byte second, third always 0) */
    data->ch1 = ((uint32_t)buf_ch1[1] << 8) | buf_ch1[0];
    data->ch0 = ((uint32_t)buf_ch0[1] << 8) | buf_ch0[0];

    /* Calculate Lux using Lite-On's simplified formula:
     *
     *   lux = (0.6 * CH0 - 0.86 * CH1) / (gain_factor * integ_ratio)
     *
     * where:
     *   gain_factor = 1/2/4/8 based on gain setting
     *   integ_ratio = integration_time_ms / 100.0
     */
    switch (ltr303_current_gain) {
        case LTR303_GAIN_1X: gain_val = 1.0f; break;
        case LTR303_GAIN_2X: gain_val = 2.0f; break;
        case LTR303_GAIN_4X: gain_val = 4.0f; break;
        case LTR303_GAIN_8X: gain_val = 8.0f; break;
        default:             gain_val = 1.0f; break;
    }

    switch (ltr303_current_integration) {
        case LTR303_INTEG_50MS:  integ_ms = 50.0f;  break;
        case LTR303_INTEG_100MS: integ_ms = 100.0f; break;
        case LTR303_INTEG_150MS: integ_ms = 150.0f; break;
        case LTR303_INTEG_200MS: integ_ms = 200.0f; break;
        case LTR303_INTEG_250MS: integ_ms = 250.0f; break;
        case LTR303_INTEG_300MS: integ_ms = 300.0f; break;
        case LTR303_INTEG_350MS: integ_ms = 350.0f; break;
        case LTR303_INTEG_400MS: integ_ms = 400.0f; break;
        case LTR303_INTEG_500MS: integ_ms = 500.0f; break;
        case LTR303_INTEG_600MS: integ_ms = 600.0f; break;
        default:                 integ_ms = 100.0f; break;
    }

    data->lux = (0.6f * (float)data->ch0 - 0.86f * (float)data->ch1)
                / (gain_val * (integ_ms / 100.0f));

    if (data->lux < 0.0f) {
        data->lux = 0.0f;
    }

    data->valid = true;
    return 0;
}
