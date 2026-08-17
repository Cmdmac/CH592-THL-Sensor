/********************************** (C) COPYRIGHT *******************************
 * File Name          : broadcaster_main.c
 * Author             : WCH (adapted for THL-Sensor)
 * Version            : V2.0
 * Date               : 2026/08/17
 * Description        : 主函数 / BLE + I2C 传感器初始化 / TMOS 主循环
 *                      读取 AHT30(温湿度) 与 LTR-303(光照)，经 BTHome 广播。
 ********************************************************************************/

#include "CONFIG.h"
#include "HAL.h"
#include "core_riscv.h"
#include "broadcaster.h"
#include "app_i2c.h"
#include "aht30.h"
#include "ltr303.h"

__attribute__((aligned(4))) uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];

#if (defined(BLE_MAC)) && (BLE_MAC == TRUE)
const uint8_t MacAddr[6] =
    {0x84, 0xC2, 0xE4, 0x03, 0x02, 0x02};
#endif

/*********************************************************************
 * @fn      Main_Circulation
 *********************************************************************/
__HIGH_CODE
__attribute__((noinline))
void Main_Circulation(void)
{
    while (1) {
        TMOS_SystemProcess();
    }
}

/*********************************************************************
 * @fn      main
 *********************************************************************/
int main(void)
{
    #if (defined(DCDC_ENABLE)) && (DCDC_ENABLE == TRUE)
        PWR_DCDCCfg(ENABLE);
    #endif
    SetSysClock(CLK_SOURCE_PLL_60MHz);

    // ---- 可选：调试串口（定义 THL_DEBUG 时启用，方便首次抓 log）----
    #if defined(THL_DEBUG)
        GPIOA_SetBits(GPIO_Pin_9);
        GPIOA_ModeCfg(GPIO_Pin_8, GPIO_ModeIN_PU);
        GPIOA_ModeCfg(GPIO_Pin_9, GPIO_ModeOut_PP_5mA);
        UART1_DefInit();
    #endif

    // ---- 唤醒 TMOS 蓝牙大管家 ----
    CH59x_BLEInit();
    HAL_Init();
    GAPRole_BroadcasterInit();

    // ---- I2C 主机初始化（PA11=SDA, PA12=SCL, 400kHz）----
    // 注意：app_i2c.c 的 i2c_app_init() 默认把 I2C 引脚配置为 PB14/PB15。
    // 若你的原理图把 I2C 接在 PA11/PA12，请同步修改 i2c_app_init() 内的引脚复用。
    i2c_app_init(0x00);

    // ---- 传感器初始化 ----
    aht30_init();   // AHT30 温湿度（I2C 0x38）
    ltr303_init(LTR303_GAIN_1X, LTR303_INTEG_100MS);  // LTR-303 光照（I2C 0x29）

    PRINT("\r\nCH592F THL-Sensor (BTHome) started\r\n");

    // ---- 启动 BTHome 广播任务 ----
    Broadcaster_Init();

    Main_Circulation();
}

/******************************** endfile @ main ******************************/
