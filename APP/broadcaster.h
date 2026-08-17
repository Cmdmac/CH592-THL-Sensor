/********************************** (C) COPYRIGHT *******************************
 * File Name          : broadcaster.h
 * Description        : BTHome v2 广播应用（CH592F + AHT30 + LTR-303）
 *******************************************************************************/

#ifndef BROADCASTER_H
#define BROADCASTER_H

#ifdef __cplusplus
extern "C" {
#endif

/*********************************************************************
 * CONSTANTS
 */

// BLE Broadcaster Task Events
#define SBP_START_DEVICE_EVT         0x0001

// THL 周期采样事件：由 RTC 唤醒后读取温湿度/光照并触发一次广播突发。
// 平时射频关闭、芯片深睡，由该事件定时唤醒发一包，让 HA 永不“不可用”。
// 注意：与 PIR 项目不同，这里没有 PIR 中断，全部走周期采样。
#define BC_EVT_SENSOR                0x0002

// 一次突发窗口结束：关闭射频，TMOS 无 BLE 事件 -> 芯片自动 halt 深睡。
#define BC_EVT_STOP_ADV              0x0004

/*********************************************************************
 * FUNCTIONS
 */

/* Task Initialization for the BLE Broadcaster Application */
extern void Broadcaster_Init(void);

/* Task Event Processor for the BLE Broadcaster Application */
extern uint16_t Broadcaster_ProcessEvent(uint8_t task_id, uint16_t events);

#ifdef __cplusplus
}
#endif

#endif /* BROADCASTER_H */
