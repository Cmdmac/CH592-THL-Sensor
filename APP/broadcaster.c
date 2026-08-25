/********************************** (C) COPYRIGHT *******************************
 * File Name          : broadcaster.c
 * Author             : WCH (adapted for THL-Sensor)
 * Version            : V2.0
 * Date               : 2026/08/17
 * Description        : BTHome v2 广播应用
 *                      周期读取 AHT30(温湿度) + LTR-303(光照)，编码为 BTHome v2
 *                      服务数据并通过 BLE 非连接广播发出，供 Home Assistant 接收。
 *********************************************************************************
 * BTHome v2 广播载荷布局 (advertData)：
 *   Flags (3B)
 *   BTHome Service Data:
 *     长度(1B) 0x16(类型) UUID=0xFCD2(2B) 标志=0x40(无加密,v2)
 *     object 0x00 packet id     (1B)
 *     object 0x01 battery        (1B, %)
 *     object 0x02 temperature    (2B, int16, 0.01 °C)
 *     object 0x03 humidity       (2B, uint16, 0.01 %)
 *     object 0x04 illuminance    (3B, uint24, 1 lx)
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
#define SAMPLE_MS          10000   // 采样间隔：10s（温湿度/光照变化慢，10s 足够）
#define ADV_FAST_MS        800     // 单次突发窗口：800ms（约 3 包，代理稳收）
#define ADV_INT_SHORT_TICKS 480    // 突发连发间隔：625us*480 = 300ms

/*********************************************************************
 * LOCAL VARIABLES
 */
static uint8_t Broadcaster_TaskID;

// GAP - SCAN RSP data (max 31 bytes)：完整设备名 + 发射功率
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

// GAP - Advertisement data (max 31 bytes)
// BTHome v2 服务数据：对象按 object id 升序排列 (00 -> 01 -> 02 -> 03 -> 04)
// 索引：[9]=packet id, [11]=battery, [13..14]=temperature,
//       [16..17]=humidity, [19..21]=illuminance
static uint8_t advertData[] = {
    // ---- Flags ----
    0x02, GAP_ADTYPE_FLAGS, 0x06,

    // ---- BTHome v2 服务数据 ----
    0x12,                     // 长度 = 18 = 1(0x16)+2(UUID)+1(标志)+14(载荷)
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

    // 0x04 illuminance (uint24, 1 lx)
    0x04, 0x00, 0x00, 0x00,
};

// packet id：每次更新广播数据时自增（0~255 回绕），让 HA 区分“新的一包”
static uint8_t g_packet_id = 0;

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
    ltr303_data_t light;
    int16_t  tx100;
    uint16_t hx100;
    uint32_t lux;
    uint8_t  bat;
    int      ret;

    // 1) 重新初始化 I2C 主机（深睡唤醒后外设可能复位，热更新最稳妥）
    i2c_app_init(0x00);

    // 1.5) 传感器上电 / 深睡唤醒后必须重新初始化：AHT30 需校准(0xBE)，LTR303 需软复位+使能。
    //      原流程漏掉 init，导致 AHT30 未校准(恒 busy, err:-3) / LTR303 未使能。
    ret = aht30_init();
    if (ret != 0) {
        PRINT("AHT30 init err:%d\r\n", ret);
    }
    ret = ltr303_init(LTR303_GAIN_1X, LTR303_INTEG_100MS);
    if (ret != 0) {
        PRINT("LTR303 init err:%d\r\n", ret);
    }

#if defined(THL_USB_LOG)
    // 诊断：扫描总线上所有 ACK 的 7-bit 地址，确认 LTR303 是否真在 0x29（或别的地址），
    //       以及 AHT30 是否在 0x38。看清"谁在总线上"是排查 -2 的关键。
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
        /* dump 原始 6 字节：区分"真 busy(bit7=0 但数据有效)"还是"读回全 0(总线异常)" */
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

    // 3) 读取光照
    ret = ltr303_read(&light);
    if (ret == 0 && light.valid) {
        lux = (uint32_t)(light.lux + 0.5f);
        if (lux > 0xFFFFFF) lux = 0xFFFFFF;
    } else {
        lux = 0;
        PRINT("LTR303 read err:%d\r\n", ret);
    }

    // 4) 电池电量（芯片内部 VBAT 测量，射频关闭时读数准）
    bat = getBatPercent();

#if defined(THL_DEBUG)
    PRINT("Temp:%d.%02dC Humi:%d.%02d%% Lux:%lu Bat:%d%%\r\n",
          tx100 / 100, tx100 % 100,
          hx100 / 100, hx100 % 100,
          (unsigned long)lux, bat);
#endif

    // 5) 编码 BTHome v2 载荷
    advertData[9]  = g_packet_id++;
    advertData[11] = bat;

    // 温度 int16 (2 补码)，小端
    advertData[13] = (uint8_t)(tx100 & 0xFF);
    advertData[14] = (uint8_t)((tx100 >> 8) & 0xFF);

    // 湿度 uint16，小端
    advertData[16] = (uint8_t)(hx100 & 0xFF);
    advertData[17] = (uint8_t)((hx100 >> 8) & 0xFF);

    // 光照 uint24，小端
    advertData[19] = (uint8_t)(lux & 0xFF);
    advertData[20] = (uint8_t)((lux >> 8) & 0xFF);
    advertData[21] = (uint8_t)((lux >> 16) & 0xFF);

    // 6) 热更新广播数据并开射频连发
    GAPRole_SetParameter(GAPROLE_ADVERT_DATA, sizeof(advertData), advertData);
    adv_set_interval(ADV_INT_SHORT_TICKS);
    {
        uint8_t adv = TRUE;
        GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, sizeof(adv), &adv);
    }

    // 7) 关闭广播任务。USB 日志(调试)模式下不自动关射频 -> 持续广播，
    //    便于 nRF Connect 稳定抓到设备，隔离"看不到广播"是占空比问题还是 RF/天线硬件问题。
    //    正式运行(无 THL_USB_LOG)仍按 ADV_FAST_MS 突发 + 深睡。
#if defined(THL_USB_LOG)
    tmos_stop_task(Broadcaster_TaskID, BC_EVT_STOP_ADV);  /* 仅清掉可能遗留的关闭任务 */
#else
    tmos_stop_task(Broadcaster_TaskID, BC_EVT_STOP_ADV);
    tmos_start_task(Broadcaster_TaskID, BC_EVT_STOP_ADV,
                    MS1_TO_SYSTEM_TIME(fast_ms));
#endif
}

/*********************************************************************
 * @fn      Broadcaster_Init
 *********************************************************************/
void Broadcaster_Init(void)
{
    Broadcaster_TaskID = TMOS_ProcessEventRegister(Broadcaster_ProcessEvent);

    {
        uint8_t initial_advertising_enable = TRUE;
        uint8_t initial_adv_event_type = GAP_ADTYPE_ADV_NONCONN_IND;

        GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED,
                             sizeof(uint8_t), &initial_advertising_enable);
        GAPRole_SetParameter(GAPROLE_ADV_EVENT_TYPE,
                             sizeof(uint8_t), &initial_adv_event_type);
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

    // 启动设备：先发一包让 HA 看到设备在线，随后进入周期采样
    if (events & SBP_START_DEVICE_EVT) {
        GAPRole_BroadcasterStartDevice(&Broadcaster_BroadcasterCBs);

        // 开机先采样并发一包，随后 STOP 关射频进入深睡
        THL_ReadAndSend(ADV_FAST_MS);

        // 启动周期采样（10s 一次）
        tmos_start_task(Broadcaster_TaskID, BC_EVT_SENSOR,
                        MS1_TO_SYSTEM_TIME(SAMPLE_MS));
        return (events ^ SBP_START_DEVICE_EVT);
    }

    // 周期采样：读传感器 -> 发一包 -> 排下一次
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
    switch (newState) {
        case GAPROLE_STARTED:
            PRINT("Initialized..\n");
            break;
        case GAPROLE_ADVERTISING:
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
