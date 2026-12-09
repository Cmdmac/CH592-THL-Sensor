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

/* THL: RF 测试模式（THL_BLE_MIN_TEST，定义于 CH592SFR.h）下，
   整个正式固件入口不编译，改由 APP/ble_test_main.c 提供最小广播测试 main()。
   删除该宏即恢复本文件。
   注意：必须在 include 之后判断——宏由上面的头文件间接包含进来。 */
#if !defined(THL_BLE_MIN_TEST)

/* THL: USB-CDC 日志所需的初始化函数（定义见 APP/usb.c，无独立头文件） */
extern void InitUSBDevPara(void);
extern void InitUSBDevice(void);
extern void USB_IRQProcessHandler(void);   /* THL: 轮询处理 USB 枚举/数据请求 */

/* THL: 关于"防睡"——此前的 thl_keepalive 高频任务已【删除】。
   原因（2026-09-14 定位为"扫不到广播"的元凶）：
   它靠"下次事件永远 <1ms 睡眠阈值"来阻止 CH59x_LowPower 睡眠，但 HAL_SLEEP=TRUE 时
   HAL_SleepInit() 已经把 RTC 触发打开(RB_RTC_TRIG_EN)并使能了 RTC 中断，
   而 R32_RTC_TRIG 只在 CH59x_LowPower 真正睡下去时才由 RTC_SetTignTime() 重装。
   于是阻止睡眠 → RTC 触发保持常开 → RTC 中断（优先级高于 BLEL_IRQn=0xF0）持续抢占，
   射频 LLE 中断被饿死：GAP 状态机照样打印 Advertising，但一个广播包都发不出去。
   正解：CONFIG.h 里 HAL_SLEEP 置 FALSE（与官方 USB-COM / Broadcaster 例程一致），
   既不睡、USB 日志也稳定，且不需要任何应用层 hack。 */

__attribute__((aligned(4))) uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];

#if (defined(BLE_MAC)) && (BLE_MAC == TRUE)
const uint8_t MacAddr[6] =
    {0x84, 0xC2, 0xE4, 0x03, 0x02, 0x02};
#endif

/*********************************************************************
 * @fn      boot_mark
 * @brief   ★ 阶段自检（2026-12-05 已完成使命，默认【关闭】）。
 *
 * 历史：正式固件比测试固件多了 I2C/传感器/ADC 初始化，任一步卡死都会导致
 *       "完全看不到广播"，且与"没烧进去"无法区分。故用 PA9 闪 n 下标记进度。
 *
 * ★ 为什么现在必须关掉（真实副作用，不是洁癖）：
 *   全部是 mDelaymS 纯忙等，1~8 累计约 14 秒，阻塞位置在
 *   CH59x_BLEInit() 之后、Broadcaster_Init() 之前 —— 这 14 秒内 TMOS 一次都不跑，
 *   BLE 协议栈的定时器/状态机全部停摆，而射频此时已初始化完毕。
 *   于是"开机 14 秒内扫不到广播"是必然的，极易被误判为"固件坏了"。
 *
 * 结论：卡点已确认（PA9 闪满 8 组 + 心跳在跳 = 全程不卡死），使命结束。
 *       若日后需要重新定位卡点，把下面 BOOT_MARK_ENABLE 打开即可，
 *       但请注意：开启后开机 14 秒内不会广播。
 *********************************************************************/
//#define BOOT_MARK_ENABLE

#define BOOT_MARK_PIN   GPIO_Pin_9

#if defined(BOOT_MARK_ENABLE)
static void boot_mark(uint8_t n)
{
    uint8_t i;
    GPIOA_ModeCfg(BOOT_MARK_PIN, GPIO_ModeOut_PP_5mA);
    for (i = 0; i < n; i++) {
        GPIOA_SetBits(BOOT_MARK_PIN);
        mDelaymS(120);
        GPIOA_ResetBits(BOOT_MARK_PIN);
        mDelaymS(180);
    }
    GPIOA_ModeCfg(BOOT_MARK_PIN, GPIO_ModeIN_Floating);
    mDelaymS(400);   /* 组间停顿，让相邻两次标记在视觉上分得开 */
}
#else
/* 关闭时为空实现：调用点保持原样，编译器会把整句优化掉，零开销 */
static void boot_mark(uint8_t n)
{
    (void)n;
}
#endif

/*********************************************************************
 * @fn      Main_Circulation
 * @brief   ★ 主循环，并用 PA9 "闪 N 下 + 停顿" 编码【当前 GAP 广播状态】。
 *
 * 为什么不用快闪/慢闪：人眼分辨频率不可靠。改为数次数，一组一组分明。
 * 每组：亮 150ms -> 灭 250ms，重复 N 次，然后停 1.5 秒。
 *
 * 数 PA9 闪了几下（每组次数固定，状态不变就一直是这个数）：
 *   闪 1 下  = GAPROLE_INIT(0)         尚未启动
 *   闪 2 下  = GAPROLE_STARTED(1)      已启动但未广播
 *   闪 3 下  = GAPROLE_ADVERTISING(2)  ★ 正在广播（协议栈认为自己发了）
 *   闪 4 下  = GAPROLE_WAITING(3)      广播已停（等下一轮/被关掉）
 *   闪 5~6 下= CONNECTED(4/5)          已连接（本工程不该出现）
 *   闪 7 下  = GAPROLE_ERROR(6)        ★ GAP 报错（参数被拒/启动失败）
 *   闪 8 下  = 状态尚未更新（0xFF）
 *
 * ★ 判读逻辑（这是本次排查的核心）：
 *   闪 3 下但仍扫不到  -> 协议栈在发，问题在射频/天线/功率
 *   闪 4 下 / 2 下     -> 广播根本没起来，问题在启动流程
 *   闪 7 下            -> 参数非法，问题在 SetParameter
 *
 * 全部用 TMOS_GetSystemClock()（单位 625us）计时 + 非阻塞状态机，
 * 绝不用延时函数，保证不会阻塞 TMOS 调度。
 *********************************************************************/
/* 时间常量：单位 tick，1 tick = 625us */
#define BLINK_ON_TICKS       240    /* 150ms 亮 */
#define BLINK_OFF_TICKS      400    /* 250ms 灭 */
#define BLINK_PAUSE_TICKS   2400    /* 1500ms 组间停顿，便于分辨每组 */

__HIGH_CODE
__attribute__((noinline))
void Main_Circulation(void)
{
    /* ★ 2026-12-09 S3：运行期【不再】用 PA9 做状态灯，统一配成浮空输入。
       原因：无 THL_ADV_LOWPOWER（分段广播）时，下面那段状态机会让 LED 按
       "150ms 亮 / 250ms 灭 / 1.5s 停顿" 循环，占空比约 18%，推挽 5mA 驱动，
       平均约 0.6~0.9mA —— 与实测静置 900uA 完全对得上。
       而 CH592 真睡眠规格只有 0.8~2.5uA，等于这颗灯一个人吃掉了两个数量级。
       上电自检仍由 boot_mark() 闪 1~5 下给出（它自己会恢复浮空），
       足够判断"走到哪一步"，运行期不需要心跳。
       ★ 若日后确实需要运行期状态灯：把这行改回 GPIO_ModeOut_PP_5mA，
         并恢复被删掉的状态机（见 git 历史），同时接受 ~0.6mA 的代价。 */
    GPIOA_ModeCfg(BOOT_MARK_PIN, GPIO_ModeIN_Floating);

    while (1) {
        TMOS_SystemProcess();
#if defined(THL_USB_LOG)
        USB_IRQProcessHandler();   /* 处理 PC 发来的 USB 枚举/数据请求（必须被主循环轮询） */
#endif

    }
}

/*********************************************************************
 * @fn      main
 *********************************************************************/
int main(void)
{
    /* DCDC 使能：电池供电必须用 DCDC（LDO 效率低、发射期电流更大）。
       2026-12-09 曾用 THL_NO_DCDC 做对照，实测关掉后静置电流无变化 → DCDC 已排除，
       故此处恢复为无条件启用（宏保留但默认关闭，仅作历史记录）。 */
    #if (defined(DCDC_ENABLE)) && (DCDC_ENABLE == TRUE)
        PWR_DCDCCfg(ENABLE);
    #endif
    SetSysClock(CLK_SOURCE_PLL_60MHz);
    boot_mark(1);          /* 1 下：时钟 + DCDC 就绪 */

#if defined(THL_SLEEP_ONLY)
    /* ★★★ 裸睡对照固件（2026-12-09，底噪定位，宏见 CH592SFR.h）
       与正式固件的唯一差别：不初始化 BLE / 不初始化 I2C 与传感器 / 不广播，只做 Sleep。
       因此这里测到的电流 = 本芯片 + 本板在"软件完全不干活"时的极限底噪。
         ≤5uA  => 芯片睡眠正常，300uA 是应用层（BLE 周期唤醒等）造成；
         ~300uA => 与软件无关，是纯硬件静耗，转查板上其他常供电器件与 PCB。
       打开期间设备不广播，HA 会掉线，这是预期的；只读电流表。 */
    HAL_SleepInit();                                          /* 打开 RTC 触发唤醒 */
    GPIOA_ModeCfg(GPIO_Pin_9, GPIO_ModeIN_Floating);           /* PA9 浮空：LED 不驱动 */
    GPIOA_ModeCfg(GPIO_Pin_14 | GPIO_Pin_15, GPIO_ModeIN_PU);  /* I2C 空闲态：输入上拉 */
    while (1) {
        RTCTigFlag = 0;
        CH59x_LowPower((uint32_t)(RTC_GetCycle32k() + 32768u)); /* 约 1s 后醒来，立刻再睡 */
    }
#endif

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
    boot_mark(2);          /* 2 下：BLE 协议栈 + HAL 初始化完成 */
    GAPRole_BroadcasterInit();
    boot_mark(3);          /* 3 下：GAP 广播角色初始化完成 */

    // ---- I2C 主机初始化（软件 bit-bang：SCL=PA14, SDA=PA15, 约 100kHz）----
    // 引脚定义在 APP/app_i2c.c 顶部的 I2C_SCL_PIN / I2C_SDA_PIN。
    // 【历史修正】此处旧注释写的是 "PA11=SDA, PA12=SCL"，与实际不符：
    //   CH592 硬件 I2C 固定在 PB14/PB15 且不可重映射到 PA，因此本工程用 GPIO 模拟；
    //   本板实际走线为 PA14(SCL) / PA15(SDA)，已与 app_i2c.c 对齐。
    i2c_app_init(0x00);
    boot_mark(4);          /* 4 下：I2C 引脚配置完成 */

    // ---- 传感器初始化 ----
    // ★ 这两步最可能长时间阻塞：若 PA14/PA15 上拉不良，每次 i2c_scl_high 会等满
    //   6000 次超时(约 200ms)，一次 I2C 事务就要好几秒。看到 4 下后不再前进，
    //   即可判定卡在传感器 I2C 通信上（不是固件逻辑问题）。
    aht30_init();   // AHT30 温湿度（I2C 0x38）
    boot_mark(5);   /* 5 下：aht30_init 已返回（无论成功或超时失败） */
    ltr303_init(LTR303_GAIN_1X, LTR303_INTEG_100MS);  // LTR-303 光照（I2C 0x29）
    boot_mark(6);   /* 6 下：ltr303_init 已返回 */

    // ---- 启动 BTHome 广播任务 ----
    Broadcaster_Init();
    boot_mark(7);   /* 7 下：广播任务已注册，事件已排队（真正上射频在主循环里） */

    // ---- THL: USB CDC 设备 ----
    //   ★ 2026-12-05 起 THL_USB_LOG 已关闭，本段整段不编译：
    //     USB 外设不初始化、USB 中断不使能 —— 这是刻意为之，不是遗漏。
    //     原因（两条独立危害）：① USB_IRQn 优先级为默认 0（最高），会抢占
    //     BLEL_IRQn(0xF0)，把射频 LLE 中断饿死，表现为"状态机说在广播但空口无包"；
    //     ② USB_Log 最多空转 500000 次(约 58ms)/条，接 USB 未开串口时会阻塞主循环。
    //     需要日志时在 CH592SFR.h 打开该宏，但上面的 A/B 两条必须同时考虑。
    #if defined(THL_USB_LOG)
        InitUSBDevPara();
        InitUSBDevice();
        PFIC_EnableIRQ(USB_IRQn);
    #endif
    boot_mark(8);   /* 8 下：初始化全部走完，即将进主循环（此后转为存活心跳） */

    PRINT("\r\nCH592F THL-Sensor (BTHome) started\r\n");

    Main_Circulation();
}

/******************************** endfile @ main ******************************/

#endif /* !THL_BLE_MIN_TEST */
