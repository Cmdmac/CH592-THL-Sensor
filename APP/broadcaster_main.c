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

/* THL: USB-CDC 日志所需的初始化函数（定义见 APP/usb.c，无独立头文件） */
extern void InitUSBDevPara(void);
extern void InitUSBDevice(void);
extern void USB_IRQProcessHandler(void);   /* THL: 轮询处理 USB 枚举/数据请求 */

/* THL: 防睡任务——USB-CDC 日志模式下 deep-sleep 会停 USB 时钟，PC 无法枚举。
   用一个高频 TMOS 周期任务(周期 1 系统 tick ≈ 625us)让"下次事件"永远 <
   SLEEP_RTC_MIN_TIME(1ms)，于是 HAL 的 CH59x_LowPower 会 return 2 不睡眠。
   全程在 APP 层实现，不修改 HAL 代码。 */
#define THL_KEEPALIVE_EVT   0x0001
static tmosTaskID thl_keepalive_TaskID;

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
        #if defined(THL_USB_LOG)
        USB_IRQProcessHandler();   /* 处理 PC 发来的 USB 枚举/数据请求（必须被主循环轮询） */
        #endif
    }
}

/*********************************************************************
 * @fn      thl_keepalive_ProcessEvent
 *
 * @brief   THL: 防睡任务——高频空操作，仅用于阻止 MCU 进入 deep-sleep，
 *          使 USB CDC 设备在 PC 枚举期间持续在线。不修改 HAL。
 *********************************************************************/
static uint16_t thl_keepalive_ProcessEvent(uint8_t task_id, uint16_t events)
{
    if (events & THL_KEEPALIVE_EVT) {
        return (events ^ THL_KEEPALIVE_EVT);   /* 空操作，仅维持 MCU 唤醒 */
    }
    return 0;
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

    // ---- THL: USB CDC 设备初始化移到 BLE/HAL 初始化之后（见 main 末尾），
    //         避免被 BLE 初始化流程冲掉 USB 外设状态，保证 PC 枚举时设备稳定在线。----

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

    // ---- 启动 BTHome 广播任务 ----
    Broadcaster_Init();

    // ---- THL: 启动 USB CDC 设备 + 防睡任务（必须在 BLE/HAL 初始化之后）----
    //   1) InitUSB* 放到最后，避免被 BLE 初始化流程冲掉 USB 外设状态；
    //   2) 防睡任务周期 1 系统 tick(≈625us) < 1ms 睡眠阈值，使 HAL 的
    //      CH59x_LowPower 直接 return 2 不睡眠，USB CDC 持续在线（不修改 HAL）；
    //   3) USB_IRQProcessHandler 已在 Main_Circulation 内轮询调用，负责应答 PC 枚举。
    //   关闭 USB 日志(删 #define THL_USB_LOG)即整条链路不生效、MCU 恢复按 HAL_SLEEP 睡眠。
    #if defined(THL_USB_LOG)
        InitUSBDevPara();
        InitUSBDevice();
        PFIC_EnableIRQ(USB_IRQn);
        thl_keepalive_TaskID = TMOS_ProcessEventRegister(thl_keepalive_ProcessEvent);
        tmos_start_reload_task(thl_keepalive_TaskID, THL_KEEPALIVE_EVT, 1);
    #endif

    PRINT("\r\nCH592F THL-Sensor (BTHome) started\r\n");

    Main_Circulation();
}

/******************************** endfile @ main ******************************/
