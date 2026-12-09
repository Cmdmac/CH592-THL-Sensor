/********************************** (C) COPYRIGHT *******************************
 * File Name          : aht30.c
 * Description        : AHT30 Temperature & Humidity Sensor Driver
 *******************************************************************************/

#include "aht30.h"
#include "app_i2c.h"
#include "CH59x_common.h"

/* Send calibration enable command before first measurement */
static int aht30_send_calibrate(void)
{
    uint8_t cmd[3] = {AHT30_CMD_CALIBRATE, 0x08, 0x00};
    return i2c_write_to(AHT30_ADDR, cmd, 3, true, true);
}

int aht30_init(void)
{
    int ret;

    /* Send calibration/initialization command */
    ret = aht30_send_calibrate();
    if (ret != 0) {
        return ret;
    }

    DelayMs(40);  /* Wait for calibration to complete */

    return 0;
}

int aht30_read(aht30_data_t *data)
{
    uint8_t cmd[3] = {AHT30_CMD_TRIGGER, 0x33, 0x00};
    uint8_t buf[6];
    int ret;
    uint8_t tries;
    uint32_t raw_hum, raw_temp;

    if (!data) {
        return -1;
    }

    data->valid = false;
    data->status = 0;

    /* Send measurement trigger command */
    ret = i2c_write_to(AHT30_ADDR, cmd, 3, true, true);
    if (ret != 0) {
        return ret;
    }

    /* ★ 先等满 80ms 再读状态字（datasheet 明确要求）：
       "主机发出测量命令(0xAC,0x33,0x00)后，未延时80ms则状态字 Bit7 可能为 1，
        此时读到的为【前一次】测量命令的温湿度数据。"
       所以先死等 80ms，让本次测量真正跑起来，再轮询 bit7。 */
    DelayMs(AHT30_MEAS_DELAY_MS);   /* 80ms，保证进入测量态 */

    /* ★★★ 2026-12-09 关键修正：状态字 bit7 的极性之前写反了。
       AHT20/AHT30 手册（表"状态位说明"）：
         Bit7 = 1 → 设备【忙】，处于测量状态，数据不可读
         Bit7 = 0 → 设备【空闲】，数据可正常读取
       原代码写成 `if (buf[0] & 0x80) break;`（注释还标成 "idle"），
       等于"读到忙就跳出、读到空闲就继续等"，与手册完全相反，必然等到超时返回 -3。
       空口实测到的状态字（0x14 / 0x18）bit7 都是 0 —— 传感器早就空闲、数据有效，
       是这段判断把好数据扔了。
       旁证：旧版每 4ms 就读一次、30 次循环，会在传感器还没测完（bit7=1）时
       立刻 break，拿到的其实是【上一次】测量的旧值 —— 那时能显示 31°C，
       看起来"正常"，实际是滞后一个周期的数据。 */
    for (tries = 0; tries < 10; tries++) {
        ret = i2c_read_from(AHT30_ADDR, buf, 6, true, 500);
        if (ret >= 6) {
            data->status = buf[0];   /* 诊断：记录最后一次状态字节 */
            if ((buf[0] & 0x80) == 0) {
                break;  /* bit7=0 -> 空闲，数据有效 */
            }
        }
        DelayMs(8);     /* 仍 busy，继续等（测量上限约 80ms，这里总余量 ~80ms） */
    }
    if (ret < 6) {
        return -2;  /* Not enough data received */
    }
    if (buf[0] & 0x80) {
        return -3;  /* Sensor still busy after timeout */
    }

    /* Parse raw data (20-bit results in upper bits) */
    raw_hum   = ((uint32_t)buf[1] << 12) | ((uint32_t)buf[2] << 4) | (buf[3] >> 4);
    raw_temp = ((uint32_t)(buf[3] & 0x0F) << 16) | ((uint32_t)buf[4] << 8) | buf[5];

    /* Convert to physical values:
     * Humidity   = raw / 2^20 * 100  (%RH)
     * Temperature = raw / 2^20 * 200 - 50 (°C)
     */
    data->humidity    = (float)raw_hum  * 100.0f / 1048576.0f;   /* 2^20 */
    data->temperature = (float)raw_temp * 200.0f / 1048576.0f - 50.0f;

    /* Clamp to reasonable ranges */
    if (data->humidity < 0.0f)    data->humidity    = 0.0f;
    if (data->humidity > 100.0f)  data->humidity    = 100.0f;
    if (data->temperature < -40.0f) data->temperature = -40.0f;
    if (data->temperature > 85.0f)  data->temperature = 85.0f;

    data->valid = true;
    return 0;
}
