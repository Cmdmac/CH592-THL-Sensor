/********************************** (C) COPYRIGHT *******************************
 * File Name          : adc.h
 * Description        : 电池电量 ADC 采样接口声明
 *******************************************************************************/

#ifndef __ADC_H__
#define __ADC_H__

#include "CH59x_common.h"

/**
 * @brief  读取芯片内置 VBAT 测量的真实电池电压 (mV)
 * @return 电池电压，单位 mV
 */
uint16_t getInternalBatVoltage_mV(void);

/**
 * @brief  读取外部 ADC 通道原始值 (PA13 / AIN3)
 * @return 12-bit ADC 原始值
 */
uint16_t getADCValue(void);

/**
 * @brief  计算电池电量百分比 (基于内部 VBAT 测量)
 * @return 0~100 (%) 的电池百分比
 */
uint8_t getBatPercent(void);

#endif /* __ADC_H__ */
