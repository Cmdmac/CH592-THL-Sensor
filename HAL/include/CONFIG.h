/********************************** (C) COPYRIGHT *******************************
 * File Name          : CONFIG.h
 * Author             : WCH
 * Version            : V1.2
 * Date               : 2022/01/18
 * Description        : 配置说明及默认值，建议在工程配置里的预处理中修改当前值
 *********************************************************************************
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for 
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 *******************************************************************************/

/******************************************************************************/
#ifndef __CONFIG_H
#define __CONFIG_H

#define	ID_CH592							0x92

#define CHIP_ID								ID_CH592

#ifdef CH59xBLE_ROM
#include "CH59xBLE_ROM.h"
#else
#include "CH59xBLE_LIB.h"
#endif

#include "CH59x_common.h"

/*********************************************************************
 【MAC】
 BLE_MAC                                    - 是否自定义蓝牙Mac地址 ( 默认:FALSE - 使用芯片Mac地址 )，需要在main.c修改Mac地址定义

 【DCDC】
 DCDC_ENABLE                                - 是否使能DCDC ( 默认:FALSE )

 【SLEEP】
 HAL_SLEEP                                  - 是否开启睡眠功能 ( 默认:FALSE )
 SLEEP_RTC_MIN_TIME                         - 非空闲模式下睡眠的最小时间（单位：一个RTC周期）
 SLEEP_RTC_MAX_TIME                         - 非空闲模式下睡眠的最大时间（单位：一个RTC周期）
 WAKE_UP_RTC_MAX_TIME                       - 等待32M晶振稳定时间（单位：一个RTC周期）
                                                                                                                            根据不同睡眠类型取值可分为： 睡眠模式/下电模式  - 45 (默认)
                                                                                                                                                                                                  暂停模式    - 45
                                                                                                                                                                                                  空闲模式    - 5
 【TEMPERATION】
 TEM_SAMPLE                                 - 是否打开根据温度变化校准的功能，单次校准耗时小于10ms( 默认:TRUE )
 
 【CALIBRATION】
 BLE_CALIBRATION_ENABLE                     - 是否打开定时校准的功能，单次校准耗时小于10ms( 默认:TRUE )
 BLE_CALIBRATION_PERIOD                     - 定时校准的周期，单位ms( 默认:120000 )
 
 【SNV】
 BLE_SNV                                    - 是否开启SNV功能，用于储存绑定信息( 默认:TRUE )
 BLE_SNV_ADDR                               - SNV信息保存地址，使用data flash最后512字节( 默认:0x77E00 )
 BLE_SNV_BLOCK                              - SNV信息保存块大小( 默认:256 )
 BLE_SNV_NUM                                - SNV信息保存数量( 默认:1 )

 【RTC】
 CLK_OSC32K                                 - RTC时钟选择，如包含主机角色必须使用外部32K( 0 外部(32768Hz)，默认:1：内部(32000Hz)，2：内部(32768Hz) )

 【MEMORY】
 BLE_MEMHEAP_SIZE                           - 蓝牙协议栈使用的RAM大小，不小于6K ( 默认:(1024*6) )

 【DATA】
 BLE_BUFF_MAX_LEN                           - 单个连接最大包长度( 默认:27 (ATT_MTU=23)，取值范围[27~516] )
 BLE_BUFF_NUM                               - 控制器缓存的包数量( 默认:5 )
 BLE_TX_NUM_EVENT                           - 单个连接事件最多可以发多少个数据包( 默认:1 )
 BLE_TX_POWER                               - 发射功率( 默认:LL_TX_POWEER_0_DBM (0dBm) )
 
 【MULTICONN】
 PERIPHERAL_MAX_CONNECTION                  - 最多可同时做多少从机角色( 默认:1 )
 CENTRAL_MAX_CONNECTION                     - 最多可同时做多少主机角色( 默认:3 )

 **********************************************************************/

/*********************************************************************
 * 默认配置值
 */
#ifndef BLE_MAC
#define BLE_MAC                             FALSE
#endif
#ifndef DCDC_ENABLE
// 【RF 排查记录 2026-12-05】曾出现"不广播"，当时怀疑本宏，改为 FALSE 后恢复，
// 但随后改回 TRUE 仍能正常广播 —— 经比对二进制确认两次 TRUE 版本的 hex 字节数
// (361631) 与 main 反汇编地址完全一致，即固件从未改变，故【DCDC 不是原因】。
// 真正变量是重新编译烧录这一动作（首次很可能未烧录成功），或上电/DCDC 启动偶发问题。
// 本板硬件已确认：VSW 经 10uH(L1) 接 VDCID，VDCID 需 4.7uF 到地，VDCIA 为独立引脚
// （0.1uF/0.47uF），与官方 CH592SCH 最小系统一致，可安全开启 DCDC。
// 注意：DCDC 启动失败在软件上无法回退 —— 内核电压塌陷后芯片已复位，处理代码执行不到。
// 若日后重现"不广播"，请先反复上电 10 次统计复现率，再怀疑电源余量。
//
// 【2026-12-05 晚 再次排查：信号强度 RSI -86dBm @ <1米，严重异常】
// 现象：能扫到广播，但 RSSI 只有 -86dBm（0dBm 发射、不到 1 米应为 -40~-60dBm），
//       且时有时无。功率差 20~40dB，靠调 TX power（最大仅 +4dBm）根本补不回来。
// 指向【供电不足】或【天线/匹配】。DCDC 若因电感虚焊/接触不良而输出电压不足，
// 会导致发射功率大幅下降 + 偶发异常，与"间歇"现象吻合。
// → 故本宏临时改 FALSE（走内部 LDO）做单变量对比：
//     RSSI 明显变好  => 锁定 DCDC/电感供电问题（硬件排查 L1 焊接与 4.7uF）
//     RSSI 无变化    => 排除 DCDC，转查天线与匹配电路
// 对比完成后请改回 TRUE（LDO 模式功耗明显更高，不适合电池运行）。
#define DCDC_ENABLE                         FALSE
#endif
#ifndef HAL_SLEEP
// 轻休眠：打开后 TMOS 空闲时自动调用 CH59x_LowPower 在广播事件间隙睡眠（见 MCU.c:148 idleCB）。
// 注：官方建议放在工程预处理宏里定义；此处直接在代码里开，方便测试。
// 【2026-09-14】RF 调试期请勿在此打开：工程预处理里已加 HAL_SLEEP=FALSE（见 .cproject
// 的 Defined symbols）。HAL_SLEEP=TRUE 时 HAL_SleepInit() 会开 RTC 触发(RB_RTC_TRIG_EN)
// 并使能 RTC 中断，而 R32_RTC_TRIG 只有 CH59x_LowPower 真正入睡时才由 RTC_SetTignTime()
// 重装——若应用层再用高频任务阻止睡眠，RTC 中断会常开抢占并饿死射频 LLE 中断
// （BLEL_IRQn 优先级 0xF0），表现为 GAP 报 Advertising 但一个广播包都发不出去。
#define HAL_SLEEP                           TRUE
#endif
#ifndef SLEEP_RTC_MIN_TIME                   
#define SLEEP_RTC_MIN_TIME                  US_TO_RTC(1000)
#endif
#ifndef SLEEP_RTC_MAX_TIME                   
#define SLEEP_RTC_MAX_TIME                  (RTC_MAX_COUNT - 1000 * 1000 * 30)
#endif
#ifndef WAKE_UP_RTC_MAX_TIME
#define WAKE_UP_RTC_MAX_TIME                US_TO_RTC(1600)
#endif
#ifndef HAL_KEY
#define HAL_KEY                             FALSE
#endif
#ifndef HAL_LED
#define HAL_LED                             FALSE
#endif
#ifndef TEM_SAMPLE
// THL: 2026-12-05 关闭 BLE 库内部温度校准（原 TRUE）。
// 原因：TEM_SAMPLE=TRUE 时 BLE 库会周期调用 HAL_GetInterTempValue()，
// 而该函数（HAL/MCU.c:278）内部是：
//     ADC_InterTSSampInit();
//     R8_ADC_CONVERT |= RB_ADC_START;
//     while(R8_ADC_CONVERT & RB_ADC_START);   <-- 【无超时】
// 本工程 adc.c 也独占 ADC（内部 VBAT 通道 + 外部 PA13 通道），两者抢同一外设。
// 若 BLE 回调插在 adc.c 采样中间，R8_ADC_CHANNEL / R8_ADC_CFG 已被改成 VBAT，
// 这个 while 可能永远等不到温度通道转换完成 -> BLE 库内部卡死 -> 射频停发。
// Broadcaster 无连接、无频偏补偿需求（室内常温），关闭只损失自动频偏微调。
#define TEM_SAMPLE                          FALSE
#endif
#ifndef BLE_CALIBRATION_ENABLE
#define BLE_CALIBRATION_ENABLE              TRUE
#endif
#ifndef BLE_CALIBRATION_PERIOD
#define BLE_CALIBRATION_PERIOD              120000
#endif
#ifndef BLE_SNV
// THL: 2026-12-05 关闭 SNV（原 TRUE）。★ 这与"首次能广播、重新上电就不广播"高度相关。
// Broadcaster 无连接、无绑定，SNV 对本工程毫无用处，却有两个实际危害：
// ① Lib_Write_Flash_592A（HAL/MCU.c:61）会 EEPROM_ERASE 整个 4KB 扇区再写回。
//    flash 擦写期间 CPU 取指停顿、射频中断被挂起 -> 直接丢广播包。
// ② 重启后库会从 SNV 恢复上次保存的 GAP 参数/状态，可能覆盖现场设置的
//    "广播使能" -> 现象正是"第一次能广播，断电重启后就不广播了"。
// 关闭后库不再读写 flash，两个问题同时消失。
#define BLE_SNV                             FALSE
#endif
#ifndef BLE_SNV_ADDR
#define BLE_SNV_ADDR                        0x77000-FLASH_ROM_MAX_SIZE
#endif
#ifndef BLE_SNV_BLOCK
#define BLE_SNV_BLOCK                       256
#endif
#ifndef BLE_SNV_NUM
#define BLE_SNV_NUM                         1
#endif
#ifndef CLK_OSC32K
#define CLK_OSC32K                          1   // 该项请勿在此修改，必须在工程配置里的预处理中修改，如包含主机角色必须使用外部32K
#endif
#ifndef BLE_MEMHEAP_SIZE
#define BLE_MEMHEAP_SIZE                    (1024*6)
#endif
#ifndef BLE_BUFF_MAX_LEN
#define BLE_BUFF_MAX_LEN                    27
#endif
#ifndef BLE_BUFF_NUM
#define BLE_BUFF_NUM                        5
#endif
#ifndef BLE_TX_NUM_EVENT
#define BLE_TX_NUM_EVENT                    1
#endif
#ifndef BLE_TX_POWER
// THL 调试期：临时从 -10dBm 提到 0dBm，排除"功率太低导致 nRF Connect 扫不到"的干扰。
// 量产省电时可改回 LL_TX_POWEER_MINUS_10_DBM（前提：ESPHome 代理离得近）。
#define BLE_TX_POWER                        LL_TX_POWEER_0_DBM
#endif
#ifndef PERIPHERAL_MAX_CONNECTION
#define PERIPHERAL_MAX_CONNECTION           1
#endif
#ifndef CENTRAL_MAX_CONNECTION
#define CENTRAL_MAX_CONNECTION              3
#endif

extern uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];
extern const uint8_t MacAddr[6];

#endif

