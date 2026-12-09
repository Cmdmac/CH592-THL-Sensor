/********************************** (C) COPYRIGHT *******************************
 * File Name          : ble_test_main.c
 * Author             : THL (based on WCH EVT EXAM/BLE/Broadcaster)
 * Description        : 最小广播测试固件——用于隔离"nRF Connect 扫不到广播"是
 *                      固件问题还是 RF/天线硬件问题。
 *
 * 逻辑（照抄官方 EVT Broadcaster，最简）：
 *   DCDC -> SetSysClock -> BLEInit/HAL_Init -> USB 日志 ->
 *   GAPRole_BroadcasterInit -> 设广播数据(100ms 间隔, ADV_NONCONN, 持续广播) ->
 *   while(1){ TMOS_SystemProcess(); }
 *
 * 无传感器、无 I2C、无自定义状态机、无 BTHome 数据。
 * 广播名: THL-RF-TEST —— ★ 名字放在 adv_data 里（不是 scan_rsp！）
 *         原因：ADV_NONCONN_IND 下主机不发 SCAN_REQ，scan_rsp 永不发送。
 *         官方 Broadcaster 同样是"名字放 adv_data"（短名 "abc"），故此处对齐。
 * 心跳:   每 2s 打印 "alive Ns"（确认固件活着）
 * 闪灯:   PA9 以 2Hz 翻转（不依赖 LED 极性），用于把"固件没起来"和
 *         "BLE/RF 没工作"两种故障分开——见下方 LED_TEST_* 注释
 *
 * 激活条件: CH592SFR.h 中 #define THL_BLE_MIN_TEST（【2026-12-05 已注释掉】，
 *           当前编译的是正式固件 broadcaster_main.c，本文件不参与编译）。
 *           需要再次做 RF 隔离测试时，取消该宏的注释即可。
 * 恢复正式固件: 删除该宏即可，本文件随之不参与编译（无 main 冲突）。
 ********************************************************************************/

#include "CONFIG.h"
#include "HAL.h"
#include "core_riscv.h"
/* 定界实验第 2/3 级需要用到：I2C 与两个传感器驱动 */
#include "app_i2c.h"
#include "aht30.h"
#include "ltr303.h"

/* 注意：必须在 include 之后判断——THL_BLE_MIN_TEST 定义在 CH592SFR.h 里，
   由上面的头文件间接包含进来 */
#if defined(THL_BLE_MIN_TEST)

/* ==================================================================
 * ★ 定界实验：TEST_STAGE
 *
 * 目的：不再猜。以【已知能正常广播】的本固件为基线，一次只加一个差异，
 *       逐级向正式固件逼近，哪一级开始扫不到广播，问题就在那一级的差异上。
 *
 * 与正式固件（broadcaster_main.c + broadcaster.c）逐行比对后，
 * 全部差异只有下面 5 处，其中 ①②③ 有实质影响：
 *   ① 正式固件在 GAPRole_BroadcasterInit() 之后多了 3 个调用：
 *        i2c_app_init() / aht30_init() / ltr303_init()
 *   ② 正式固件在 StartDevice 之后立刻调 THL_ReadAndSend()（约 300ms 纯忙等）
 *   ③ 正式固件 adv_data 是 31B BTHome 服务数据；本固件是 22B 厂商数据
 *   ④ 广播间隔：正式 480 ticks(300ms) vs 本固件 160 ticks(100ms)（次要）
 *   ⑤ 参数设置在 Broadcaster_Init() 内 vs 本固件 main() 内（结构差异，无实质影响）
 *
 * TEST_STAGE 取值：
 *   1 = 基线，不含任何差异          → 必须能广播（验证实验本身有效）
 *   2 = 基线 + ① 传感器初始化        → 若失效，元凶是 ①②③ 中的 ①
 *   3 = 基线 + ① + ③ BTHome 31B     → 若失效，元凶是 ③
 *   ② 已单独修正（正式固件改为 StartDevice 后立即返回），故第 3 级不含它。
 *
 * 判读：灯在闪 = 固件活着（2Hz）；扫描器能扫到 THL-RF-TEST = 该级正常。
 *
 * 【进度记录】
 *   2026-12-05  第 1 级已验证：能正常广播 → 基线可信，实验有效。
 *   2026-12-05  第 2 级已验证：能正常广播 → 差异①（I2C/传感器初始化）排除。
 *   2026-12-05  第 3 级已验证：扫不到！→ 元凶锁定为【31B BTHome 广播数据】。
 *               传感器初始化、StartDevice 时序、两处均无关。
 *   2026-12-05  第 4 级已验证：能看到 THL-Sen → 同为 31B / 同为 19B 段，
 *               仅把 AD type 从 0x16 换成 0xFF 就正常。
 *               ★ 结论：元凶 = AD type 0x16 服务数据段（不是长度！）。
 *   2026-12-05  第 5 级（当前）：0x16 段从 19B 缩到 7B、总长降到 19B，
 *               区分"类型不可用"与"段太长"。
 * ================================================================== */
#define TEST_STAGE      5

/* THL: USB-CDC 日志所需的初始化函数（定义见 APP/usb.c） */
extern void InitUSBDevPara(void);
extern void InitUSBDevice(void);
extern void USB_IRQProcessHandler(void);

__attribute__((aligned(4))) uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];

/* 广播间隔：160 * 0.625us = 100ms（官方默认，最小允许值 160） */
#define TEST_ADV_INTERVAL       160

/* TMOS 事件位 */
#define TEST_START_EVT          0x0001  /* 启动广播 */
#define TEST_HB_EVT             0x0002  /* 2s 心跳打印 */
#define TEST_LED_EVT            0x0004  /* 250ms 翻转 PA9（2Hz 闪灯自检） */

/* PA9 闪灯自检：本工程中 PA9 完全空闲（已逐项排查）——
     DEBUG 宏未定义 → UART1 未启用，PA9 不被占用
     HAL_LED = FALSE  → HAL_LedInit() 不跑；且 HAL 的 LED1 在 PB15，非 PA9
     usb.c 的 DebugInit()（占 PA9）调用处本就被注释
     I2C 在 PA14/PA15，ADC 在 PB14/PA13 → 均不冲突
   用途：把两类完全不同的故障分开——
     灯在闪   → 固件 + TMOS 都在跑 → 再扫不到广播，问题在 BLE/RF 配置
     灯完全不闪 → 固件根本没起来（时钟/下载/死循环）→ 别再调广播参数了 */
#define LED_TEST_PIN            GPIO_Pin_9
#define LED_TEST_PERIOD_MS      250     /* 250ms 翻转一次 = 2Hz 方波 */

static void led_test_init(void)
{
    GPIOA_ModeCfg(LED_TEST_PIN, GPIO_ModeOut_PP_5mA);
    GPIOA_SetBits(LED_TEST_PIN);        /* 上电先置高，便于立刻肉眼确认 */
}

static void led_test_toggle(void)
{
    /* 用"翻转"而非置位/清位 → 与 LED 接法无关：
       对地接（高电平点亮）或对 VCC 接（低电平点亮）都能看到闪，
       省掉一次"灯不亮是不是接反了"的往返排查 */
    GPIOA_InverseBits(LED_TEST_PIN);
}

static tmosTaskID test_TaskID;
static uint32_t hb_cnt = 0;

/* 扫描响应：完整设备名（★ 注意 ADV_NONCONN_IND 下这段永远不会被发送，
   只保留作对照；真正被扫到的名字在下面 adv_data 的 local name 段。
   如将来切到 GAP_ADTYPE_ADV_SCAN_IND，这段才会生效。） */
static uint8_t scan_rsp_data[] = {
    0x0C, GAP_ADTYPE_LOCAL_NAME_COMPLETE,
    'T', 'H', 'L', '-', 'R', 'F', '-', 'T', 'E', 'S', 'T',
};

/* 广播数据：Flags + 厂商自定义 "THL1" + 完整设备名 "THL-RF-TEST"
   结构对齐官方 Broadcaster（flags -> 自定义段 -> local name）：
     3B(flags) + 6B(厂商段) + 13B(名字段) = 22B ≤ 31B（legacy 上限）
   ★ 一个广播包里只允许出现【一个】Local Name 段（BLE 规范），
     两段并存时各主机解析行为不一致（nRF Connect / iOS / Android 各取其一），
     做 A/B 对比时会分不清名字是哪段来的 → 这里只留完整名。 */
#if (TEST_STAGE == 3)
/* ===== 第 3 级：换成正式固件的 31B BTHome 服务数据（逐字节复制，验证差异③）=====
   与 broadcaster.c 的 advertData 完全一致：3B Flags + 19B 服务数据 + 9B 短名 = 31B
   注意设备短名仍是 THL-Sen（31B 顶满，放不下完整名），扫描时应看到 THL-Sen。
   【结果：扫不到 —— 元凶确认是这份 31B 广播数据】 */
static uint8_t adv_data[] = {
    0x02, GAP_ADTYPE_FLAGS, 0x06,
    0x12, GAP_ADTYPE_SERVICE_DATA, 0xD2, 0xFC, 0x40,
    0x00, 0x00,        /* packet id */
    0x01, 0x00,        /* battery */
    0x02, 0x00, 0x00,  /* temperature */
    0x03, 0x00, 0x00,  /* humidity */
    0x05, 0x00, 0x00, 0x00,  /* illuminance (0x05! 0x04 是 pressure) */
    0x08, GAP_ADTYPE_LOCAL_NAME_SHORT, 'T', 'H', 'L', '-', 'S', 'e', 'n',
};
#elif (TEST_STAGE == 4)
/* ===== 第 4 级：长度仍是 31B，但把 BTHome 服务数据段(0x16)换成厂商数据段(0xFF) =====
   目的：把"长度太满"和"服务数据段本身"这两个可能彻底分开。
   长度、段数、短名全部与第 3 级相同，唯一差别是中间那段的 AD 类型和内容。

     3B Flags + 19B 厂商数据段 + 9B 短名 = 31B（与第 3 级长度完全相同）

   判读：
     能广播  -> 31B 长度没问题，元凶是 0x16 服务数据段（UUID/格式/库不支持）
     不能广播 -> 元凶是 31B 顶满（legacy adv 上限，库分配/边界问题） */
static uint8_t adv_data[] = {
    0x02, GAP_ADTYPE_FLAGS, 0x06,
    /* 厂商数据段：len=0x12(18) = 1(type) + 17(value)
       value = 4 字节公司 ID + 13 字节数据 = 17 */
    0x12, GAP_ADTYPE_MANUFACTURER_SPECIFIC,
    0x49, 0x02, 0x00, 0x00,                     /* 公司 ID (4B) */
    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,   /* 13B 填充 */
    0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD,
    /* 短名 9B（与第 3 级相同，便于扫描器同样显示 THL-Sen） */
    0x08, GAP_ADTYPE_LOCAL_NAME_SHORT, 'T', 'H', 'L', '-', 'S', 'e', 'n',
};
#elif (TEST_STAGE == 5)
/* ===== 第 5 级：只留一个【短】的 0x16 服务数据段 =====
   目的：区分"0x16 类型不被接受"与"0x16 段 19B 太长"。
   与第 3 级的唯一差别：0x16 段从 19B 缩到 7B，其余结构不变。

     3B Flags + 7B 服务数据段(len=0x06) + 9B 短名 = 19B

   服务数据段内容：type(0x16) + UUID(2B, FCD2 小端) + 3B 数据(0x40 标志 + 2 个字段)
   ★ 总长 19B 远小于已证明安全的 22B（第 1 级），排除总长因素。

   判读：
     能广播  -> 0x16 类型可用，问题只是"段太长" → 可缩短 BTHome 载荷适配
     不能广播 -> 0x16 类型在本库/本角色下根本不可用 → 需换承载方式 */
static uint8_t adv_data[] = {
    0x02, GAP_ADTYPE_FLAGS, 0x06,
    /* 服务数据：len=0x06 = 1(type) + 2(UUID) + 3(data) */
    0x06, GAP_ADTYPE_SERVICE_DATA, 0xD2, 0xFC, 0x40, 0x00, 0x00,
    0x08, GAP_ADTYPE_LOCAL_NAME_SHORT, 'T', 'H', 'L', '-', 'S', 'e', 'n',
};
#elif (TEST_STAGE == 6)
/* ===== 第 6 级（2026-12-08 新增）：完整 19B BTHome 服务数据 + 【不设备名】 =====
   总长 22B = 3B Flags + 19B 服务数据（比第 3 级少了 9B 名字段）。
   目的：第 3 级(31B / 0x16 / 19B段)扫不到、第 4 级(31B / 0xFF / 19B段)能扫到、
         第 5 级(19B / 0x16 / 7B段)能扫到 —— 由第 4 级可知【31B 总长本身没问题】，
         所以剩下的唯一嫌疑是"0x16 段的长度"。本级固定 0x16 段仍为 19B，
         但把总长降到 22B（第 1 级已验证 22B 绝对安全），从而单独考这一段。

   判读：
     能广播   -> 19B 的 0x16 段可用 → 第 3 级那次失败无法复现（很可能是 12-05
                 供电异常期的偶发）→ 正式固件的 31B 值得直接重烧验证
     不能广播 -> 0x16 段一长就发不出去（同为 19B 的 0xFF 能发、7B 的 0x16 能发）
                 → 名字段那 9B 与完整传感器数据不能共存，必须取舍
   ★ 数据是全 0 静态值：本实验只关心"能否上射频"，不关心数值。 */
static uint8_t adv_data[] = {
    0x02, GAP_ADTYPE_FLAGS, 0x06,
    0x12, GAP_ADTYPE_SERVICE_DATA, 0xD2, 0xFC, 0x40,
    0x00, 0x00,        /* packet id */
    0x01, 0x00,        /* battery */
    0x02, 0x00, 0x00,  /* temperature */
    0x03, 0x00, 0x00,  /* humidity */
    0x05, 0x00, 0x00, 0x00,  /* illuminance (0x05! 0x04 是 pressure) */
};
#elif (TEST_STAGE == 7)
/* ===== 第 7 级：第 6 级的对照组 —— 同样是 22B，只把 0x16 换成 0xFF =====
   若 6 不能广播、7 能广播 → 元凶是 0x16 服务数据段（与长度无关）
   若 6、7 都能广播        → 19B 段没问题，回到第 3 级去查"31B 顶满" */
static uint8_t adv_data[] = {
    0x02, GAP_ADTYPE_FLAGS, 0x06,
    0x12, GAP_ADTYPE_MANUFACTURER_SPECIFIC,
    0x49, 0x02, 0x00, 0x00,                     /* 公司 ID (4B) */
    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,   /* 13B 填充 */
    0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD,
};
#else
static uint8_t adv_data[] = {
    0x02, GAP_ADTYPE_FLAGS, GAP_ADTYPE_FLAGS_BREDR_NOT_SUPPORTED,
    0x05, GAP_ADTYPE_MANUFACTURER_SPECIFIC, 'T', 'H', 'L', '1',
    0x0C, GAP_ADTYPE_LOCAL_NAME_COMPLETE,
    'T', 'H', 'L', '-', 'R', 'F', '-', 'T', 'E', 'S', 'T',
    /* 官方 Broadcaster 的短名，留作 A/B 对照用（需要时取消注释，届时
       必须同时注释掉上面的完整名段，否则会出现两个 Local Name）： */
    // 0x04, GAP_ADTYPE_LOCAL_NAME_SHORT, 'a', 'b', 'c',
};
#endif

/* 编译期校验：广播载荷不得超过 31 字节 */
typedef char test_adv_len_static_assert[(sizeof(adv_data) <= B_MAX_ADV_LEN) ? 1 : -1];

static void Test_StateCB(gapRole_States_t newState);

/* GAP 广播角色回调（官方 Broadcaster 同款：状态回调 + NULL） */
static gapRolesBroadcasterCBs_t test_BroadcasterCBs = {
    Test_StateCB,
    NULL,
};

/*********************************************************************
 * @fn      Test_StateCB
 * @brief   GAP 状态变化回调——打印广播状态机走到哪一步
 */
static void Test_StateCB(gapRole_States_t newState)
{
    switch (newState) {
        case GAPROLE_STARTED:
            PRINT("GAP role started\r\n");
            break;
        case GAPROLE_ADVERTISING:
            PRINT("Advertising (RF TEST)..\r\n");
            break;
        case GAPROLE_WAITING:
            PRINT("Waiting..\r\n");
            break;
        case GAPROLE_ERROR:
            PRINT("GAP ERROR!\r\n");
            break;
        default:
            break;
    }
}

/*********************************************************************
 * @fn      Test_ProcessEvent
 * @brief   测试任务事件处理
 */
static uint16_t Test_ProcessEvent(uint8_t task_id, uint16_t events)
{
    if (events & SYS_EVENT_MSG) {
        uint8_t *pMsg;
        if ((pMsg = tmos_msg_receive(test_TaskID)) != NULL) {
            tmos_msg_deallocate(pMsg);
        }
        return (events ^ SYS_EVENT_MSG);
    }

    if (events & TEST_START_EVT) {
        GAPRole_BroadcasterStartDevice(&test_BroadcasterCBs);
        return (events ^ TEST_START_EVT);
    }

    if (events & TEST_HB_EVT) {
        hb_cnt += 2;
        PRINT("alive %ds\r\n", hb_cnt);
        return (events ^ TEST_HB_EVT);
    }

    if (events & TEST_LED_EVT) {
        led_test_toggle();
        return (events ^ TEST_LED_EVT);
    }

    return 0;
}

/*********************************************************************
 * @fn      Main_Circulation
 * @brief   主循环（与官方 Broadcaster 完全一致：__HIGH_CODE 把循环放到
 *          RAM(.highcode) 执行，避免 BLE 库操作 flash 时取指冲突）
 */
__HIGH_CODE
__attribute__((noinline))
void Main_Circulation()
{
    while(1)
    {
        TMOS_SystemProcess();
#if defined(THL_USB_LOG)
        USB_IRQProcessHandler();   /* 应答 PC 的 USB 枚举/数据请求（必须被主循环轮询） */
#endif
    }
}

/*********************************************************************
 * @fn      main
 * @brief   最小广播测试入口（官方 EVT Broadcaster 顺序）
 */
int main(void)
{
#if (defined DCDC_ENABLE) && (DCDC_ENABLE == TRUE)
    PWR_DCDCCfg(ENABLE);
#endif
    SetSysClock(CLK_SOURCE_PLL_60MHz);

    /* PA9 闪灯自检：放在最前面（早于任何可能卡死的初始化），
       这样"灯闪/不闪"才真实反映固件有没有跑到主循环 */
    led_test_init();

    /* BLE 协议栈 + HAL 初始化（TMOS 时基等） */
    CH59x_BLEInit();
    HAL_Init();

    /* USB CDC 日志：必须在 BLE/HAL 初始化之后启动（避免被冲掉） */
#if defined(THL_USB_LOG)
    InitUSBDevPara();
    InitUSBDevice();
    PFIC_EnableIRQ(USB_IRQn);
#endif

    PRINT("\r\n=== THL RF TEST: minimal broadcaster ===\r\n");
    PRINT("PA9 LED blink on (2Hz)\r\n");

    /* GAP 广播角色：ADV_NONCONN_IND，100ms 间隔，三信道全开，上电即广播 */
    GAPRole_BroadcasterInit();

#if (TEST_STAGE >= 2)
    /* ===== 差异 ①：加入正式固件的 I2C / 传感器初始化 =====
       位置与正式固件完全一致：在 GAPRole_BroadcasterInit() 之后、
       设置广播参数之前。★ 只初始化，不读取（读取是差异 ②，已单独修正）。
       若本级就扫不到广播，元凶即 I2C 通信阻塞（SCL 被拉死时
       i2c_scl_high() 单次要等约 200ms，几次事务就能拖垮启动）。 */
    i2c_app_init(0x00);
    aht30_init();
    ltr303_init(LTR303_GAIN_1X, LTR303_INTEG_100MS);
#endif

    {
        uint8_t  adv_enable = TRUE;
        uint8_t  adv_type   = GAP_ADTYPE_ADV_NONCONN_IND;
        uint8_t  adv_chan   = GAP_ADVCHAN_ALL;
        uint16_t adv_int    = TEST_ADV_INTERVAL;

        GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED,
                             sizeof(uint8_t), &adv_enable);
        GAPRole_SetParameter(GAPROLE_ADV_EVENT_TYPE,
                             sizeof(uint8_t), &adv_type);
        GAPRole_SetParameter(GAPROLE_ADVERT_DATA,
                             sizeof(adv_data), adv_data);
        GAPRole_SetParameter(GAPROLE_SCAN_RSP_DATA,
                             sizeof(scan_rsp_data), scan_rsp_data);
        GAPRole_SetParameter(GAPROLE_ADV_CHANNEL_MAP,
                             sizeof(uint8_t), &adv_chan);
        GAP_SetParamValue(TGAP_DISC_ADV_INT_MIN, adv_int);
        GAP_SetParamValue(TGAP_DISC_ADV_INT_MAX, adv_int);
    }

    /* 注册测试任务：启动广播 + 2s 心跳 + 250ms 闪灯
       注意：此处【不能】再加"防睡任务"——HAL_SLEEP=FALSE 时本就无休眠；
       若把 HAL_SLEEP 改回 TRUE，用高频任务阻止睡眠会让 R32_RTC_TRIG 永不重装、
       RTC 中断常开并饿死射频 LLE 中断（详见 CONFIG.h 中 HAL_SLEEP 处注释）。
       闪灯任务周期 250ms 远大于 SLEEP_RTC_MIN_TIME(1ms)，本身不构成防睡，
       与上述问题无关。 */
    test_TaskID = TMOS_ProcessEventRegister(Test_ProcessEvent);
    tmos_set_event(test_TaskID, TEST_START_EVT);
    tmos_start_reload_task(test_TaskID, TEST_HB_EVT, MS1_TO_SYSTEM_TIME(2000));
    tmos_start_reload_task(test_TaskID, TEST_LED_EVT,
                           MS1_TO_SYSTEM_TIME(LED_TEST_PERIOD_MS));

    Main_Circulation();
}

/******************************** endfile @ main ******************************/

#endif /* THL_BLE_MIN_TEST */
