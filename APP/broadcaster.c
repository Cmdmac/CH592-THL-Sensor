/********************************** (C) COPYRIGHT *******************************
 * File Name          : broadcaster.c
 * Author             : WCH (adapted for THL-Sensor)
 * Version            : V2.0
 * Date               : 2026/08/17
 * Description        : BTHome v2 广播应用
 *                      周期读取 AHT30(温湿度) + 电池电量，编码为 BTHome v2
 *                      服务数据并通过 BLE 非连接广播发出，供 Home Assistant 接收。
 *                      本板未焊 LTR303 → 默认不发 illuminance（见 THL_HAS_LIGHT）。
 *********************************************************************************
 * BTHome v2 广播载荷布局（THL_HAS_LIGHT = 0，本板默认）：
 *
 * 【advertData】共 30B（上限 31B，余 1B）
 *   Flags (3B)                                                          [0..2]
 *   BTHome Service Data:
 *     长度(1B)=0x0E 0x16(类型) UUID=0xFCD2(2B) 标志=0x40(无加密,v2)      [3..7]
 *     object 0x00 packet id     (1B)                                    [8..9]
 *     object 0x01 battery        (1B, %)                                [10..11]
 *     object 0x02 temperature    (2B, int16, 0.01 °C)                   [12..14]
 *     object 0x03 humidity       (2B, uint16, 0.01 %)                   [15..17]
 *   Complete Local Name "THL-Sensor" (12B)                              [18..29]
 *
 *   THL_HAS_LIGHT = 1 时（带照度的板子）：多一个 object 0x05 illuminance (4B)，
 *   总长 31B，名字自动退化为 Shortened Local Name "THL-Sen" (9B)。
 *
 * 【scanRspData】共 15B —— 完整名 + 发射功率，经 SCAN_RSP 发出
 *     Complete Local Name "THL-Sensor" (12B) + Tx Power (3B)
 *
 * ★★★ 两条硬约束，都已实测踩过，不要再试 ★★★
 *
 * ① Flags 段绝对不能删。
 *    曾为在 adv_data 里塞下完整名而删掉 Flags(3B)（31-3+3=31 正好）。
 *    结果：整包被静默过滤，现象是「完全看不到广播」——不是名字不对，是设备消失。
 *    Flags 是广播包的有效性标识，主机/扫描器普遍依赖它。
 *
 * ② 广播类型不能改成 ADV_SCAN_IND(0x02)。
 *    曾为让 scanRspData 生效而把 NONCONN_IND 改成 SCAN_IND。
 *    结果：同样完全看不到广播，且无任何错误日志。
 *    原因：GAPRole_Broadcaster 角色实现位于闭源的 libCH59xBLE.a，
 *          它只按 Broadcaster 语义（不可连接、不可扫描）工作，不接受 SCAN_IND。
 *    → 与官方 EVT/EXAM/BLE/Broadcaster 保持一致：只用 NONCONN_IND。
 *
 * 三者叠加的后果：adv_data 只有 31B。带照度时 Flags 3 + 服务数据 19 = 22，
 * 只剩 9B 只够 7 字符短名；本板去掉照度后服务数据是 15B，才腾出 12B 放完整名。
 *
 * ★ 31B 是硬上限：以后要新增 BTHome 对象，必须先腾出等长空间，
 *   否则会超限被协议栈截断 —— 表现为服务数据或设备名整段消失。
 * ★ object id 必须按升序排列；照度是 0x05，0x04 是压力（踩过，见下方注释）。
 *******************************************************************************/

#include "CONFIG.h"
#include "devinfoservice.h"
#include "broadcaster.h"
#include "adc.h"
#include "app_i2c.h"
#include "aht30.h"
#include "ltr303.h"

/*********************************************************************
 * 周期采样 / 突发参数 (1 TMOS tick = 625us)
 */
#define SAMPLE_MS          120000  // 采样间隔：120s（CR2032 供电；原 10s -> 60s -> 现 120s）
#define ADV_FAST_MS        800     // 低功耗模式的单次突发窗口：800ms（30ms 间隔下约 26 包）
#define ADV_CONT_MS        400     // 开窗时长：400ms（30ms 间隔下约 13 包）
/* ★★ 功耗档位沿革（原 9500=95% → 3000=30% → 1000=10% → 400 → 1000 → 400）
   配合 SAMPLE_MS 120s，占空比 = 400/120000 = 0.33%。
   ★ 2026-12-10 采样间隔 60s -> 120s（用户决定）：底噪（100~150µA）远大于应用层功耗，
     省下的这几个 µA 短期看不出差别，但先把架构做对，等底噪解决了直接受益。
     ★★ 硬约束：120s 必须 < HA 的不可用阈值 UNAVAILABLE_TRACK_SECONDS = 300s（5 分钟）。
        120s 留了 2.5 轮的余量，可以容忍连续丢 2 包；再往上加到 300s 就会频繁掉线。
        这也是为什么 120s 是这个项目采样间隔的【实际上限】，不要再往上加。
   电流分摊（估）：
     射频  13 包 × 1.5ms / 120s × 8mA ≈ 1.3µA
     MCU   忙等约 120ms / 120s × 2.5mA ≈ 2.5µA
     睡眠  ≈ 2µA
     合计  ≈ 6µA  → CR2032(200mAh 可用) 理论约 1000+ 天，实际受自放电与脉冲损耗限制
   为什么保留 30ms 的包密度：400ms 窗口内仍能发 13 包，HA/代理的扫描窗口不易整轮错过；
   把间隔拉大到 100ms 只能省 1~2µA，却显著降低命中率，不划算。
   约束：400ms 窗口必须 < SAMPLE_MS，否则没有"广播关闭"的空档来更新载荷。 */
/* ★ 2026-12-09 S1：突发连发间隔 300ms -> 30ms（480 -> 48 tick）。
   动机：800ms 窗口在 300ms 间隔下只能发 2~3 包，接收端（HA 主机蓝牙/代理）的扫描窗口
        很容易整轮错过 —— 这正是"低功耗档在 HA 里掉线"的直接原因，而不是广播逻辑坏了。
   效果：同样 800ms 窗口能发约 26 包，命中率提升约 8 倍，而【占空比一点没变】。
         所以这一步不是省电，是给后面压缩窗口（S2）铺路：窗口越短，越依赖高的包密度。
   ★ 后续：窗口在 400ms（0.67%）和 1000ms（1.67%）之间来回过两次，最终定在 400ms；
     30ms 的包密度始终保持不动 —— 它是可靠性底线，跟窗口大小无关，别再动它。
   约束：BLE 规范最小广播间隔 20ms；48 tick = 30ms，合法且留有余量。
         不要再往 20ms 以下压，协议栈会拒。 */
#define ADV_INT_SHORT_TICKS 48     // 625us*48 = 30ms

/*********************************************************************
 * LOCAL VARIABLES
 */
static uint8_t Broadcaster_TaskID;

// GAP - SCAN RSP data (max 31 bytes)：完整设备名 + 发射功率 —— 共 15B
// ★ 当前广播类型是 ADV_NONCONN_IND(0x03)，主机不发 SCAN_REQ，本段
//   【不会上射频】，nRF Connect 里看不到这里的完整名（这是硬约束，见文件头① ②）。
//   保留本数组只为将来改用 BLE5 扩展广播、或厂商角色支持可扫描广播时能直接生效。
static uint8_t scanRspData[] = {
    // complete local name "THL-Sensor"
    0x0B,                                 // length
    GAP_ADTYPE_LOCAL_NAME_COMPLETE, 0x54, // 'T'
    0x48,                                // 'H'
    0x4C,                                // 'L'
    0x2D,                                // '-'
    0x53,                                // 'S'
    0x65,                                // 'e'
    0x6E,                                // 'n'
    0x73,                                // 's'
    0x6F,                                // 'o'
    0x72,                                // 'r'

    // Tx power level
    0x02,                     // length
    GAP_ADTYPE_POWER_LEVEL, 0 // 0 dBm
};

// GAP - Advertisement data (max 31 bytes) —— 无照度时 30B（余 1B），带照度时 31B
// BTHome v2 服务数据：对象按 object id 升序排列 (00 -> 01 -> 02 -> 03，带照度再加 05)
// ★ Flags 段必须保留：曾尝试去掉 Flags(3B) 换取完整名，结果整包被扫描器过滤，
//   表现为"完全看不到广播"。Flags 是广播包的"有效性标识"，缺了会被静默丢弃。
// ★ 完整名走 scanRspData（配合 ADV_SCAN_IND 生效）；adv_data 里的名字长度
//   随 BTHome 载荷自动变化（见下方 THL_HAS_LIGHT 说明）。
// 字段偏移见下方 ADV_OFS_* 宏（改本数组必须同步，否则数据会写错位置）

/* ★★ 本板硬件是否装了 LTR303（照度）★★
   本板（THL-V1.1）实际只焊了 AHT30：I2C 扫描只返回 0x38，没有 0x29。
   故默认 0 —— ① 不发 illuminance 对象；② 不去碰 LTR303（省掉每次采样
   110ms 的积分等待，以及一条必然失败的 err 日志）。
   去掉照度腾出 4 字节后，完整名 "THL-Sensor"(12B) 正好放得下，总长 30B。
   换成带 LTR303 的板子时改成 1：服务数据回到 19B，名字自动退化为
   短名 "THL-Sen"，总长仍是 31B（两套布局都有编译期断言兜底）。 */
#ifndef THL_HAS_LIGHT
#define THL_HAS_LIGHT   0
#endif

#if THL_HAS_LIGHT
  #define BTHOME_PAYLOAD_LEN   14   /* packet id 2 + bat 2 + temp 3 + humi 3 + lux 4 */
  #define ADV_NAME_TYPE        GAP_ADTYPE_LOCAL_NAME_SHORT
  #define ADV_NAME_CHARS       'T','H','L','-','S','e','n'
  #define ADV_NAME_AD_LEN      9    /* 1 len + 1 type + 7 字符 */
#else
  #define BTHOME_PAYLOAD_LEN   10   /* packet id 2 + bat 2 + temp 3 + humi 3 */
  #define ADV_NAME_TYPE        GAP_ADTYPE_LOCAL_NAME_COMPLETE
  #define ADV_NAME_CHARS       'T','H','L','-','S','e','n','s','o','r'
  #define ADV_NAME_AD_LEN      12   /* 1 len + 1 type + 10 字符 */
#endif

/* 服务数据 AD 的长度字节值 = 1(type) + 2(UUID) + 1(标志) + 载荷 */
#define SVC_DATA_AD_LEN     (4 + BTHOME_PAYLOAD_LEN)

static uint8_t advertData[] = {
    // ---- Flags（★ 必须保留，见上方说明）----
    0x02, GAP_ADTYPE_FLAGS, 0x06,   // bit1 通用可发现 + bit2 不支持 BR/EDR

    // ---- BTHome v2 服务数据 ----
    SVC_DATA_AD_LEN,          // 14（无照度）/ 18（有照度）
    GAP_ADTYPE_SERVICE_DATA,  // 0x16
    0xD2, 0xFC,               // UUID = 0xFCD2 (BTHome v2, little-endian)
    0x40,                     // 标志 = 无加密 + 版本 2

    // 0x00 packet id（每次更新自增，用于 HA 去重）
    0x00, 0x00,

    // 0x01 battery (%)
    0x01, 0x00,

    // 0x02 temperature (int16, 0.01 °C)
    0x02, 0x00, 0x00,

    // 0x03 humidity (uint16, 0.01 %)
    0x03, 0x00, 0x00,

#if THL_HAS_LIGHT
    // 0x05 illuminance (uint24, 0.01 lx)  ★ 不是 0x04！
    // 0x04 在 BTHome v2 里是 pressure(压力, uint24, 0.01 hPa)，
    // 写成 0x04 会让 HA 凭空多出一个 0.00 hPa 的压力实体，而照度收不到。
    0x05, 0x00, 0x00, 0x00,
#endif

    // ---- 设备名 ----
    // 无照度：完整名 "THL-Sensor"（30B，还剩 1B 余量）
    // 有照度：短名  "THL-Sen"    （31B，顶满）
    (ADV_NAME_AD_LEN - 1), ADV_NAME_TYPE, ADV_NAME_CHARS,
};

/* ===== advertData 字段偏移（★ 唯一真相来源，运行期写值只用这些宏）=====
   无照度布局（默认，总长 30B）：
          [0]=0x02 Flags段长 [1]=0x01 [2]=0x06
          [3]=0x0E 段长 [4]=0x16 [5..6]=UUID [7]=BTHome标志
          [8]=0x00 obj  [9]=packet id 值
          [10]=0x01 obj [11]=battery 值
          [12]=0x02 obj [13..14]=temperature 值
          [15]=0x03 obj [16..17]=humidity 值
          [18]=0x0B 名字段长 [19]=0x09 完整名类型 [20..29]="THL-Sensor"
   有照度时：服务数据多 4B（0x05 对象），名字段后移到 [22]，
          段长 0x12（18），名字退化为 [22]=0x08 [23]=0x08 [24..30]="THL-Sen"。
   注意：若去掉 Flags(3B)，以下偏移全部要 -3。 */
#define ADV_OFS_PACKET_ID   (9)
#define ADV_OFS_BATTERY     (11)
#define ADV_OFS_TEMP        (13)
#define ADV_OFS_HUMI        (16)
#if THL_HAS_LIGHT
  #define ADV_OFS_LUX       (19)
  #define ADV_OFS_NAME      (22)
#else
  #define ADV_OFS_NAME      (18)
#endif

/* 编译期校验（任一不成立则编译报错，杜绝"静默写错位置"）：
   1) 载荷不得超过 legacy adv 上限 31 字节（超了会被协议栈截断）
   2) 对象区必须连续，中间不许有空隙：
      无照度 → 湿度占 [16..17]，名字段必须紧接 [18]
      有照度 → [18] 是 0x05 这个 id 字节，光照值从 [19] 开始
   3) 名字段长度必须正好填到数组末尾（防止删/加对象后名字段长度没跟上）
   4) 有照度时，光照值结束处必须紧接名字段 */
typedef char adv_data_len_static_assert[(sizeof(advertData) <= B_MAX_ADV_LEN) ? 1 : -1];
#if THL_HAS_LIGHT
typedef char adv_ofs_consistency_assert[((ADV_OFS_HUMI + 3) == ADV_OFS_LUX) ? 1 : -1];
typedef char adv_lux_ofs_assert[((ADV_OFS_LUX + 3) == ADV_OFS_NAME) ? 1 : -1];
#else
typedef char adv_ofs_consistency_assert[((ADV_OFS_HUMI + 2) == ADV_OFS_NAME) ? 1 : -1];
#endif
typedef char adv_name_len_assert[((ADV_OFS_NAME + ADV_NAME_AD_LEN) == sizeof(advertData)) ? 1 : -1];

// packet id：每次更新广播数据时自增（0~255 回绕），让 HA 区分“新的一包”
static uint8_t g_packet_id = 0;

/* GAP 广播状态（供主循环编码成 PA9 闪灯频率，见 broadcaster.h 说明）。
   初值取一个"非 ADVERTISING"的值：在 StartDevice 真正成功之前，
   主循环一定显示慢闪 —— 这样"慢闪"就明确代表"广播还没起来"。 */
volatile uint8_t g_gap_adv_state = 0xFF;

/* ★★ 广播健康自愈（2026-12-09）★★
   问题现象：设备放着不动，几小时后 HA 里变 unavailable；手动断电再上电立刻恢复。
   "断电重启能恢复"说明射频、天线、供电都正常 —— 是【协议栈广播状态卡死】。
   成因：THL_ReadAndSend() 里用 GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, TRUE)
        每轮重新点火，但返回值一律没检查。GAPRole 内部维护着一个"使能标志"，
        若某次 FALSE（BC_EVT_STOP_ADV）或 TRUE 因协议栈忙而未真正生效，
        标志与实际状态就会不一致 —— 之后再设同一个值会被判定"无变化"而静默忽略，
        广播永久停在关闭态，直到复位。CR2032 上这更易发生（电压低、时序裕度小）。
   对策：用状态回调做闭环确认。每轮采样开头检查【上一轮】是否真的进过 ADVERTISING，
        连续 ADV_HEALTH_MAX_MISS 轮没有 -> 软复位，效果等同手动断电重启。
   ★ 2026-12-10 采样间隔改 120s 后，阈值必须同步收到 1 轮：
        2 轮 × 120s = 240s，已经贴到 HA 的 300s 不可用阈值上，留给复位+重连的余量不足，
        HA 侧很可能先变 unavailable 再恢复（用户看到的就是"闪断"）。
        1 轮 × 120s = 120s，复位后最多再过 120s 就能重新被扫到，远小于 300s。
        代价：偶发单轮漏确认会多一次软复位 —— 可接受，复位本身不丢数据（下一轮重采）。
        ★ 阈值的判据是【时间】不是【轮数】：以后若再改 SAMPLE_MS，
          请按 ceil(150s / SAMPLE_MS) 重算，保证判定窗口不超过 HA 阈值的一半。 */
#if (SAMPLE_MS >= 100000)
  #define ADV_HEALTH_MAX_MISS   1   /* ≥100s 采样：1 轮 = 120s */
#else
  #define ADV_HEALTH_MAX_MISS   2   /* ≤60s 采样：2 轮 = 120s */
#endif

static uint8_t s_adv_health_miss = 0;        /* 连续未确认轮数 */
static volatile uint8_t s_adv_confirmed = 1; /* 本轮是否确认进过 ADVERTISING。
                                                初值 1：首次采样前还没广播过，不能算失败。 */

/*********************************************************************
 * LOCAL FUNCTIONS
 */
static void Broadcaster_ProcessTMOSMsg(tmos_event_hdr_t *pMsg);
static void Broadcaster_StateNotificationCB(gapRole_States_t newState);

// 设置广播间隔（单位：TMOS tick，1 tick = 625us）。广播进行中实时切换生效。
static void adv_set_interval(uint16_t ticks)
{
    GAP_SetParamValue(TGAP_DISC_ADV_INT_MIN, ticks);
    GAP_SetParamValue(TGAP_DISC_ADV_INT_MAX, ticks);
}

/* 开广播，并【检查写入是否真的被协议栈接受】。
 * 返回 1 = 参数已接受；0 = 被拒绝（协议栈忙 / 当前状态不允许）。
 *
 * ★★★ 2026-12-09 补上的漏洞：此前所有 GAPRole_SetParameter 的返回值一律没检查。
 *   后果：一旦某次 ADVERT_ENABLED 写入被静默丢弃，gapRole 内部的"使能标志"
 *         与实际射频状态就会不一致；之后再写同一个值，会被判成"无变化"而直接忽略，
 *         广播于是永久停在关闭态 —— 只有复位才能恢复。
 *         这正是"放久了 HA 变不可用、手动断电重启又好了"的机制之一。
 *   本函数做两道确认：
 *     ① 检查 SetParameter 的返回值；
 *     ② 读回 GAPROLE_ADVERT_ENABLED（gapRole 内部值是同步写入的，可立即读）。
 *   注意：这里只确认"参数被接受"，不确认"射频真的发出去了"；
 *         后者由 Broadcaster_StateNotificationCB 的 GAPROLE_ADVERTISING 状态闭环确认。
 */
static uint8_t adv_enable_checked(void)
{
    uint8_t   adv = TRUE;
    uint8_t   rb  = FALSE;
    bStatus_t st;

    st = GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, sizeof(adv), &adv);
    if (st != SUCCESS) {
        PRINT("ADVERT_ENABLED set fail: 0x%02X\r\n", st);
        return 0;
    }

    if (GAPRole_GetParameter(GAPROLE_ADVERT_ENABLED, &rb) == SUCCESS) {
        if (rb != TRUE) {
            PRINT("ADVERT_ENABLED readback != TRUE\r\n");
            return 0;
        }
    }
    /* 读不出来就不判失败，避免把"不支持读取"误判成故障而频繁复位 */
    return 1;
}

/*********************************************************************
 * PROFILE CALLBACKS
 */
static gapRolesBroadcasterCBs_t Broadcaster_BroadcasterCBs = {
    Broadcaster_StateNotificationCB, // Profile State Change Callbacks
    NULL
};

/*********************************************************************
 * 读取传感器并填充 BTHome 载荷，然后触发一次广播突发
 *
 *   - 深睡唤醒后先重新初始化 I2C（CH592 外设寄存器可能被复位），再读传感器。
 *   - 温度/湿度/光照/电量共同编码进 advertData，开射频连发 ADV_FAST_MS。
 *   - 必须在 TMOS 任务上下文调用（SBP_START_DEVICE_EVT / BC_EVT_SENSOR 均满足）。
 *
 * @param fast_ms  本次突发开射频的时长(ms)，到时由 BC_EVT_STOP_ADV 关射频。
 *********************************************************************/
static void THL_ReadAndSend(uint16_t fast_ms)
{
    aht30_data_t  th;
#if THL_HAS_LIGHT
    ltr303_data_t light;
#endif
    int16_t  tx100;
    uint16_t hx100;
#if THL_HAS_LIGHT
    uint32_t lux;       /* 原始照度，单位 lx（仅用于打印） */
    uint32_t lux_x100;  /* 上射频的值：lx × 100（BTHome factor 0.01） */
#endif
    uint8_t  bat;
    int      ret;

    /* ★ 广播健康自愈（见文件上方 ADV_HEALTH_MAX_MISS 说明）：
       先结算【上一轮】的广播是否真的起来过，再干本轮的活。
       s_adv_confirmed 由 Broadcaster_StateNotificationCB() 在进入
       GAPROLE_ADVERTISING 时置 1；这里读后清零，用来判定下一轮。
       连续 ADV_HEALTH_MAX_MISS 轮都没进过 ADVERTISING（120s 采样下 = 120s），说明状态机已卡死，
       软复位整机 —— 与用户手动断电重启等效，但不需要人动手。 */
    if (s_adv_confirmed) {
        s_adv_confirmed = 0;      /* 清零，等本轮开播后由回调重新置 1 */
        s_adv_health_miss = 0;
    } else if (++s_adv_health_miss >= ADV_HEALTH_MAX_MISS) {
        PRINT("ADV health: stuck %d rounds -> soft reset\r\n", s_adv_health_miss);
        SYS_ResetExecute();       /* 不返回 */
    }

    // 1) 重新初始化 I2C 主机（深睡唤醒后外设可能复位，热更新最稳妥）
    i2c_app_init(0x00);

    // 1.5) 传感器上电 / 深睡唤醒后必须重新初始化：AHT30 需校准(0xBE)，LTR303 需软复位+使能。
    //      原流程漏掉 init，导致 AHT30 未校准(恒 busy, err:-3) / LTR303 未使能。
    ret = aht30_init();
    if (ret != 0) {
        PRINT("AHT30 init err:%d\r\n", ret);
    }
#if THL_HAS_LIGHT
    ret = ltr303_init(LTR303_GAIN_1X, LTR303_INTEG_100MS);
    if (ret != 0) {
        PRINT("LTR303 init err:%d\r\n", ret);
    }
#endif

#if defined(THL_I2C_SCAN)
    // 诊断：扫描总线上所有 ACK 的 7-bit 地址，确认 LTR303 是否真在 0x29（或别的地址），
    //       以及 AHT30 是否在 0x38。看清"谁在总线上"是排查 -2 的关键。
    // ★ 默认关闭（宏在 CH592SFR.h）：总线被拉死时这 112 次 probe 会让主循环冻结
    //   数十秒以上，排查"卡在哪一步"期间必须关掉。
    {
        uint8_t a;
        PRINT("I2C scan:");
        for (a = 0x08; a <= 0x77; a++) {
            if (i2c_probe(a) == 0) {
                PRINT(" 0x%02X", a);
            }
        }
        PRINT("\r\n");
    }
#endif

    // 2) 读取温湿度
    ret = aht30_read(&th);
    if (ret == 0 && th.valid) {
        tx100 = (int16_t)(th.temperature * 100.0f);
        hx100 = (uint16_t)(th.humidity * 100.0f);
    } else {
        tx100 = 0;
        hx100 = 0;
        PRINT("AHT30 read err:%d\r\n", ret);
#if defined(THL_USB_LOG)
        /* dump 原始 6 字节：区分"真忙（bit7=1，测量没完成）"还是"读回全 0（总线异常）" */
        {
            uint8_t rb[6];
            i2c_write_to(AHT30_ADDR, (uint8_t[]){AHT30_CMD_TRIGGER, 0x33, 0x00}, 3, true, true);
            DelayMs(AHT30_MEAS_DELAY_MS);
            if (i2c_read_from(AHT30_ADDR, rb, 6, true, 500) == 6) {
                PRINT("  AHT30 raw: %02X %02X %02X %02X %02X %02X\r\n",
                      rb[0], rb[1], rb[2], rb[3], rb[4], rb[5]);
            } else {
                PRINT("  AHT30 raw: read failed\r\n");
            }
        }
#endif
    }

#if THL_HAS_LIGHT
    // 3) 读取光照（本板无 LTR303，整段不参与编译）
    ret = ltr303_read(&light);
    if (ret == 0 && light.valid) {
        lux = (uint32_t)(light.lux + 0.5f);
    } else {
        lux = 0;
        PRINT("LTR303 read err:%d\r\n", ret);
    }

    /* BTHome v2 的 illuminance(0x05) 因子是 0.01 lx → 空口必须发 lux*100。
       （此前直接把 lux 发出去，读数会相差 100 倍，且当时 object id 还写错成 0x04。
         uint24 上限 16777215 → 最大可表示 167772.15 lx，够用。） */
    lux_x100 = (lux > 167772u) ? 0xFFFFFFu : (lux * 100u);
#endif

    // 4) 电池电量（芯片内部 VBAT 测量，射频关闭时读数准）
    bat = getBatPercent();

#if defined(THL_DEBUG) || defined(THL_USB_LOG)
  #if THL_HAS_LIGHT
    PRINT("Temp:%d.%02dC Humi:%d.%02d%% Lux:%lu Bat:%d%%\r\n",
          tx100 / 100, tx100 % 100,
          hx100 / 100, hx100 % 100,
          (unsigned long)lux, bat);
  #else
    PRINT("Temp:%d.%02dC Humi:%d.%02d%% Bat:%d%%\r\n",
          tx100 / 100, tx100 % 100,
          hx100 / 100, hx100 % 100, bat);
  #endif
#endif

    // 5) 编码 BTHome v2 载荷（偏移用 ADV_OFS_* 宏，勿写死数字）
    advertData[ADV_OFS_PACKET_ID] = g_packet_id++;
    advertData[ADV_OFS_BATTERY]   = bat;

    // 温度 int16 (2 补码)，小端
    advertData[ADV_OFS_TEMP]     = (uint8_t)(tx100 & 0xFF);
    advertData[ADV_OFS_TEMP + 1] = (uint8_t)((tx100 >> 8) & 0xFF);

    // 湿度 uint16，小端
    advertData[ADV_OFS_HUMI]     = (uint8_t)(hx100 & 0xFF);
    advertData[ADV_OFS_HUMI + 1] = (uint8_t)((hx100 >> 8) & 0xFF);

#if THL_HAS_LIGHT
    // 光照 uint24，小端（object id 0x05，值为 lx×100）
    advertData[ADV_OFS_LUX]     = (uint8_t)(lux_x100 & 0xFF);
    advertData[ADV_OFS_LUX + 1] = (uint8_t)((lux_x100 >> 8) & 0xFF);
    advertData[ADV_OFS_LUX + 2] = (uint8_t)((lux_x100 >> 16) & 0xFF);
#endif

    // 6) 热更新广播数据
    //    ★★★ 2026-12-09 实测纠正：本协议栈【不接受】在"广播进行中"更新广播数据。
    //      表现：GAPRole_SetParameter(GAPROLE_ADVERT_DATA, ...) 返回被忽略，
    //            空口上的载荷一直是最初那份全 0 的 advertData —— 设备能看到、
    //            名字正常、服务数据长度正常，但 packet id / 温度 / 湿度 / 电量全是 00。
    //      这就是"广播正常但数据全 0"的根因（12-08 版本能出数据，是因为它每轮
    //      都是"先开广播 800ms 再关掉"，更新载荷时广播恰好是关着的）。
    //    → 因此：更新载荷之前，必须让广播处于【已关闭】状态；
    //      更新完成后再使能一次，协议栈会带着新载荷重新开播。
    //      持续/准持续模式靠下面第 7 步的"开窗-关窗"保证这一点，不要图省事去掉。
    GAPRole_SetParameter(GAPROLE_ADVERT_DATA, sizeof(advertData), advertData);
    adv_set_interval(ADV_INT_SHORT_TICKS);

    // 7) 广播占空比 / 自愈。
    //    ★ 由 THL_ADV_LOWPOWER 独立控制，【不再】挂在 THL_USB_LOG 上——
    //      否则"关日志"会顺带把广播从持续变成 8% 占空比，一次改动动两个变量，
    //      排查结论直接失效（这是踩过的坑，见 CH592SFR.h 中该宏的说明）。
    //    ★ 无宏（当前）= 分段广播：每轮开 ADV_CONT_MS(400ms)、其余时间关射频。
    //      那段关闭窗口有两个作用：① 省电（主要）② 给下一轮"更新载荷"留空（见上一步）。
#if defined(THL_ADV_LOWPOWER)
    /* 低功耗模式：本次只广播 fast_ms，到时由 BC_EVT_STOP_ADV 关射频 */
    if (!adv_enable_checked()) {
        s_adv_health_miss++;      /* 写入被拒：计入健康失败，由下一轮决定是否复位 */
    }
    tmos_stop_task(Broadcaster_TaskID, BC_EVT_STOP_ADV);
    tmos_start_task(Broadcaster_TaskID, BC_EVT_STOP_ADV,
                    MS1_TO_SYSTEM_TIME(fast_ms));
#else
    /* 分段广播模式：读完传感器 -> 载荷已更新（此时广播是关的）-> 重新开播，
       并预约 ADV_CONT_MS 后关射频，为下一轮留出约 (SAMPLE_MS - ADV_CONT_MS) 的
       关闭窗口 —— 该窗口既保证下一轮"更新载荷"时广播是关的，也是唯一的省电来源。
       ★ 这里必须【无条件】使能，不能写成"只在掉出 ADVERTISING 时才使能"：
         因为每轮结束 BC_EVT_STOP_ADV 都会主动把广播关掉，若只在异常时才使能，
         广播会永久停在关闭状态（或者首次之后再也不更新）。
       ★ 2026-12-09：使能改为 adv_enable_checked()，会检查返回值并读回确认。
         写入一旦被协议栈丢弃，就在这里当场发现，不再依赖"下一轮才发现"。 */
    if (!adv_enable_checked()) {
        s_adv_health_miss++;      /* 写入被拒：计入健康失败，由下一轮决定是否复位 */
    }
    tmos_stop_task(Broadcaster_TaskID, BC_EVT_STOP_ADV);
    tmos_start_task(Broadcaster_TaskID, BC_EVT_STOP_ADV,
                    MS1_TO_SYSTEM_TIME(ADV_CONT_MS));
#endif

    /* ★★ 2026-12-09 A 项（底噪定位）：本轮 I2C 事务已全部结束，把 SCL/SDA 从
       "内部上拉"释放成"浮空输入"，再进入约 59 秒的睡眠窗口。

       为什么：i2c_app_init() 配的是 GPIO_ModeIN_PU，这条内部上拉在整个睡眠期间
       一直挂在 VDD 上。只要线上有任一通向 GND 的微小通路（助焊剂残留、外部下拉、
       器件 ESD 结构），就是持续的几十 uA 漏电 —— 沁恒官方给出的经验值是单个 IO
       约 60uA，与实测 100uA 底噪同一量级。释放后电平由外部上拉电阻决定，
       这本来就是开漏 I2C 的标准空闲态。

       为什么放在这里而不是别处：必须在【所有】I2C 读写之后（aht30_init/read
       都已返回），且在进入睡眠之前。下一轮开头 i2c_app_init() 会自动把两根线
       重新配回 GPIO_ModeIN_PU，总线功能不受影响。

       ★ 如果改完发现温度湿度变成 0（I2C 读失败），说明板上没有外部上拉电阻，
         把这一句注释掉即可回退。 */
    i2c_pins_float_for_sleep();
}

/*********************************************************************
 * @fn      Broadcaster_Init
 *********************************************************************/
void Broadcaster_Init(void)
{
    Broadcaster_TaskID = TMOS_ProcessEventRegister(Broadcaster_ProcessEvent);

    {
        /* ★ 2026-12-09：初始【不】开广播，改为等第一次采样把真实数据写进去之后再开。
           原因：advertData 的初值里温度/湿度/电量/packet id 全是 0，
                 若此时就把广播开起来，头 10 秒空口上发的是一包"看起来合法但全 0"
                 的 BTHome 数据（HA 会先建出 0.00°C 的实体）。
                 更关键的是——本协议栈不接受"广播进行中"更新载荷（见 THL_ReadAndSend
                 第 6 步说明），先开播反而会把第一次更新吞掉。
           代价：上电后约 650ms 才开始广播（500ms 等到采样 + 约 150ms 读传感器）。 */
        uint8_t initial_advertising_enable = FALSE;
        /* 广播类型：ADV_NONCONN_IND(0x03) —— 不可连接、不可扫描。
           ★ 实测结论（2026-12-05，两次踩坑）：本工程必须用 0x03，不要改成
             ADV_SCAN_IND(0x02)。GAPRole_Broadcaster 角色实现在闭源的
             libCH59xBLE.a 里，把类型设成 SCAN_IND 后设备直接从扫描列表中消失
             （包不上空口或角色启动被拒），且无任何错误日志。
             同理也不能去掉 adv_data 的 Flags 段（同样导致整包被过滤）。
           代价：scan_rsp 永不上射频，所以 scanRspData 里的完整名看不到，
                设备名只能取 adv_data 里的短名 "THL-Sen"。 */
        uint8_t initial_adv_event_type = GAP_ADTYPE_ADV_NONCONN_IND;
        uint8_t adv_channel_map = GAP_ADVCHAN_ALL; /* 37|38|39 三信道全开（对齐 PIR-BTHome 参考工程） */

        GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED,
                             sizeof(uint8_t), &initial_advertising_enable);
        GAPRole_SetParameter(GAPROLE_ADV_EVENT_TYPE,
                             sizeof(uint8_t), &initial_adv_event_type);
        GAPRole_SetParameter(GAPROLE_ADV_CHANNEL_MAP,
                             sizeof(uint8_t), &adv_channel_map);
        GAPRole_SetParameter(GAPROLE_ADVERT_DATA,
                             sizeof(advertData), advertData);
        GAPRole_SetParameter(GAPROLE_SCAN_RSP_DATA,
                             sizeof(scanRspData), scanRspData);
    }

    adv_set_interval(ADV_INT_SHORT_TICKS);

    tmos_set_event(Broadcaster_TaskID, SBP_START_DEVICE_EVT);
}

/*********************************************************************
 * @fn      Broadcaster_ProcessEvent
 *********************************************************************/
uint16_t Broadcaster_ProcessEvent(uint8_t task_id, uint16_t events)
{
    if (events & SYS_EVENT_MSG) {
        uint8_t *pMsg;
        if ((pMsg = tmos_msg_receive(Broadcaster_TaskID)) != NULL) {
            Broadcaster_ProcessTMOSMsg((tmos_event_hdr_t *)pMsg);
            tmos_msg_deallocate(pMsg);
        }
        return (events ^ SYS_EVENT_MSG);
    }

    // 启动设备：先让广播真正站起来，再开始采样
    if (events & SBP_START_DEVICE_EVT) {
        GAPRole_BroadcasterStartDevice(&Broadcaster_BroadcasterCBs);

        /* ★★★ 2026-12-05 关键修复：绝对不要在这里立即调用 THL_ReadAndSend()。

           原因（这是"测试固件能广播、正式固件不能"的根本差异）：
           THL_ReadAndSend() 内含约 250~300ms 的【纯忙等】：
               aht30_init() 校准      DelayMs(40)
               aht30_read() 测量      DelayMs(80)
               ltr303_init()          DelayMs(10)
               ltr303_read() 积分     DelayMs(110)
               getBatPercent()        mDelaymS(10) + 11 次 ADC
           这些 Delay / mDelay 都是死循环空转，期间 TMOS_SystemProcess() 一次都不跑。

           而 GAPRole_BroadcasterStartDevice() 只是把"启动广播"这件事排进协议栈，
           真正把射频拉起来、把首包发出去，需要 TMOS 持续调度若干轮才能完成。
           紧接着阻塞 300ms，等于把刚点着的火立刻捂灭 —— 报文发不出去，
           且时序被打乱后再难恢复。测试固件 ble_test_main.c 在 StartDevice 之后
           立刻 return，主循环畅通无阻，所以它一直正常。

           改法：StartDevice 后立刻返回，让 TMOS 空跑 500ms 把广播彻底稳住，
           再由 BC_EVT_SENSOR 去读传感器。 */
        tmos_start_task(Broadcaster_TaskID, BC_EVT_SENSOR,
                        MS1_TO_SYSTEM_TIME(500));

        return (events ^ SBP_START_DEVICE_EVT);
    }

    // 周期采样：读传感器 -> 更新载荷并（在低功耗模式下）触发一次广播突发
    if (events & BC_EVT_SENSOR) {
        THL_ReadAndSend(ADV_FAST_MS);
        tmos_start_task(Broadcaster_TaskID, BC_EVT_SENSOR,
                        MS1_TO_SYSTEM_TIME(SAMPLE_MS));
        return (events ^ BC_EVT_SENSOR);
    }

    // 突发窗口结束：关射频。TMOS 无 BLE 事件 -> CH59x_LowPower 自动 halt 深睡。
    if (events & BC_EVT_STOP_ADV) {
        uint8_t adv = FALSE;
        GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, sizeof(adv), &adv);
        return (events ^ BC_EVT_STOP_ADV);
    }

    return 0;
}

/*********************************************************************
 * @fn      Broadcaster_ProcessTMOSMsg
 *********************************************************************/
static void Broadcaster_ProcessTMOSMsg(tmos_event_hdr_t *pMsg)
{
    switch (pMsg->event) {
        default:
            break;
    }
}

/*********************************************************************
 * @fn      Broadcaster_StateNotificationCB
 *********************************************************************/
static void Broadcaster_StateNotificationCB(gapRole_States_t newState)
{
    /* ★ 记录状态给主循环做闪灯编码（这是不用 USB 就能读出 GAP 状态的唯一途径） */
    g_gap_adv_state = (uint8_t)newState;

    switch (newState) {
        case GAPROLE_STARTED:
            PRINT("Initialized..\n");
            break;
        case GAPROLE_ADVERTISING:
            /* ★ 闭环确认：广播真的起来了，刷新健康标志（供下一轮 THL_ReadAndSend 结算） */
            s_adv_confirmed = 1;
            PRINT("Advertising..\n");
            break;
        case GAPROLE_WAITING:
            // 深睡架构下，突发结束回到 WAITING 是【正常】态（射频已关，即将深睡）
            PRINT("Waiting (radio off -> deep sleep)\n");
            break;
        case GAPROLE_ERROR:
            PRINT("Error.. re-enable advertising\n");
            {
                uint8_t adv = TRUE;
                GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED,
                                     sizeof(adv), &adv);
            }
            break;
        default:
            break;
    }
}
