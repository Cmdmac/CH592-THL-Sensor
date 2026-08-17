/********************************** (C) COPYRIGHT *******************************
 * File Name          : Main.c
 * Author             : WCH
 * Version            : V2.0
 * Date               : 2026/08/17
 * Description        : CH592F + AHT30(温湿度) + LTR-303ALS-01(光照) 读取演示
 *********************************************************************************
 * 硬件连接:
 *   PA11  -> SDA  (I2C)
 *   PA12  -> SCL  (I2C)
 *   AHT30    地址 0x38, 温湿度传感器
 *   LTR-303  地址 0x29, 环境光传感器 (ADDR=GND)
 *******************************************************************************/

#include "CH59x_common.h"
#include "app_i2c.h"
#include "aht30.h"
#include "ltr303.h"

/* ====== 采样间隔 (ms) ======= */
#define SAMPLE_INTERVAL_MS   2000

int main(void)
{
    aht30_data_t  th;
    ltr303_data_t light;
    int ret;

    /* 系统时钟初始化 */
    SetSysClock(CLK_SOURCE_PLL_60MHz);

    /* UART1 初始化 (用于打印调试信息) */
    GPIOA_SetBits(GPIO_Pin_9);
    GPIOA_ModeCfg(GPIO_Pin_8, GPIO_ModeIN_PU);
    GPIOA_ModeCfg(GPIO_Pin_9, GPIO_ModeOut_PP_5mA);
    UART1_DefInit();

    PRINT("\r\n");
    PRINT("========================================\r\n");
    PRINT("  CH592F THL-Sensor Demo\r\n");
    PRINT("  AHT30 + LTR-303ALS-01\r\n");
    PRINT("========================================\r\n");

    /* I2C 主机模式初始化 (400kHz, PA11=SDA, PA12=SCL) */
    GPIOB_ModeCfg(GPIO_Pin_14 | GPIO_Pin_15, GPIO_ModeIN_PU);
    i2c_app_init(0x00);  /* 主机地址不参与寻址，填0即可 */

    PRINT("[I2C] Host mode initialized @ 400kHz\r\n");

    /* ---- 初始化 AHT30 温湿度传感器 ---- */
    ret = aht30_init();
    if (ret == 0) {
        PRINT("[AHT30] Init OK (addr: 0x%02X)\r\n", AHT30_ADDR);
    } else {
        PRINT("[AHT30] Init FAILED! ret=%d\r\n", ret);
    }

    /* ---- 初始化 LTR-303ALS-01 光照传感器 ---- */
    /*
     * 参数说明:
     *   gain = 1X       (室内环境足够; 弱光可改为 4X/8X)
     *   integration = 100ms (平衡响应速度与精度)
     */
    ret = ltr303_init(LTR303_GAIN_1X, LTR303_INTEG_100MS);
    if (ret == 0) {
        PRINT("[LTR303] Init OK (addr: 0x%02X)\r\n", LTR303_ADDR);
    } else {
        PRINT("[LTR303] Init FAILED! ret=%d\r\n", ret);
    }

    PRINT("\r\n--- Start sampling (every %d ms) ---\r\n\r\n", SAMPLE_INTERVAL_MS);

    /* ====== 主循环: 周期读取并串口输出 ====== */
    while (1) {
        /* --- 读取温湿度 --- */
        ret = aht30_read(&th);
        if (ret == 0 && th.valid) {
            PRINT("Temp: %.1f C   Humi: %.1f %%RH",
                  th.temperature, th.humidity);
        } else {
            PRINT("Temp: --.- C   Humi: --.- %%RH  [err:%d]", ret);
        }

        /* --- 读取光照 --- */
        ret = ltr303_read(&light);
        if (ret == 0 && light.valid) {
            PRINT("   Lux: %.1f   (CH0:%u CH1:%u)\r\n",
                  light.lux, (unsigned)light.ch0, (unsigned)light.ch1);
        } else {
            PRINT("   Lux: ---.--   [err:%d]\r\n", ret);
        }

        DelayMs(SAMPLE_INTERVAL_MS);
    }
}
