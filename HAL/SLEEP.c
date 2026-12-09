/********************************** (C) COPYRIGHT *******************************
 * File Name          : SLEEP.c
 * Author             : WCH
 * Version            : V1.2
 * Date               : 2022/01/18
 * Description        : 睡眠配置及其初始化
 *********************************************************************************
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for 
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 *******************************************************************************/

/******************************************************************************/
/* 头文件包含 */
#include "HAL.h"

/*******************************************************************************
 * @fn          CH59x_LowPower
 *
 * @brief       启动睡眠
 *
 * @param   time    - 唤醒的时间点（RTC绝对值）
 *
 * @return      state.
 */
uint32_t CH59x_LowPower(uint32_t time)
{
#if(defined(HAL_SLEEP)) && (HAL_SLEEP == TRUE)
    volatile uint32_t i;
    uint32_t time_sleep, time_curr;
    unsigned long irq_status;
    
    // 提前唤醒
    if (time <= WAKE_UP_RTC_MAX_TIME) {
        time = time + (RTC_MAX_COUNT - WAKE_UP_RTC_MAX_TIME);
    } else {
        time = time - WAKE_UP_RTC_MAX_TIME;
    }

    SYS_DisableAllIrq(&irq_status);
    time_curr = RTC_GetCycle32k();
    // 检测睡眠时间
    if (time < time_curr) {
        time_sleep = time + (RTC_MAX_COUNT - time_curr);
    } else {
        time_sleep = time - time_curr;
    }
    
    // 若睡眠时间小于最小睡眠时间或大于最大睡眠时间，则不睡眠
    if ((time_sleep < SLEEP_RTC_MIN_TIME) || 
        (time_sleep > SLEEP_RTC_MAX_TIME)) {
        SYS_RecoverIrq(irq_status);
        return 2;
    }

    RTC_SetTignTime(time);
    SYS_RecoverIrq(irq_status);
  #if(DEBUG == Debug_UART1) // 使用其他串口输出打印信息需要修改这行代码
    while((R8_UART1_LSR & RB_LSR_TX_ALL_EMP) == 0)
    {
        __nop();
    }
  #endif
    // LOW POWER-sleep模式
    if(!RTCTigFlag)
    {
        /* ★ 2026-12-09 复核对齐（本行参数已恢复原样，勿再删 RB_XT_PRE_EN）
           【实测结论】去掉 RB_XT_PRE_EN 后：静置电流无改善，发射期反而 900uA -> 1.2mA。
                     属反向优化，已回退。
           【源码真相，见 SRC/StdPeriphDriver/CH59x_pwr.c:310/322】
             第 310 行 `R16_POWER_PLAN &= ~RB_XT_PRE_EN;` 是【无条件】执行的，
             所以参数里这个标志在寄存器层面根本不会生效 —— 它字面上"XT 提前使能"的含义是假的。
             第 322 行 `if((rm & RB_XT_PRE_EN) == 0) R8_PLL_CONFIG |= (1 << 5);`
             才是它真正的唯一作用：**不传该标志 = 睡眠时关闭 PLL**。
             => 传 RB_XT_PRE_EN（原样）表示睡眠期间【保持 PLL 运行】，唤醒后立即可用；
                不传则关 PLL，唤醒需重锁，代价体现在发射期电流上升（实测 1.2mA）。
           【300uA 底噪的真正来源，尚未处理】
             CH59x_pwr.c:299-300 在每次睡眠前把 HSE 驱动电流拉到 150% 额定：
                 x32Mpw = (x32Mpw & 0xfc) | 0x03;  // 150%
             32M 晶振在 150% 驱动下本身就是 200~300uA 量级，与实测静置 300uA 吻合。
             若要继续压底噪，应改这里（150% -> 100%，0x03 -> 0x02），但那属于 SRC 驱动库，
             且会削弱唤醒后的起振裕度，需单独验证 BLE 时序，未获同意前不动。 */
        LowPower_Sleep(RB_PWR_RAM2K | RB_PWR_RAM24K | RB_PWR_EXTEND | RB_XT_PRE_EN);
        HSECFG_Current(HSE_RCur_100); // 降为额定电流(低功耗函数中提升了HSE偏置电流)
        i = RTC_GetCycle32k();
        while(i == RTC_GetCycle32k());
        return 0;
    }
#endif
    return 3;
}

/*******************************************************************************
 * @fn      HAL_SleepInit
 *
 * @brief   配置睡眠唤醒的方式   - RTC唤醒，触发模式
 *
 * @param   None.
 *
 * @return  None.
 */
void HAL_SleepInit(void)
{
#if(defined(HAL_SLEEP)) && (HAL_SLEEP == TRUE)
    sys_safe_access_enable();
    R8_SLP_WAKE_CTRL |= RB_SLP_RTC_WAKE; // RTC唤醒
    sys_safe_access_disable();
    sys_safe_access_enable();
    R8_RTC_MODE_CTRL |= RB_RTC_TRIG_EN;  // 触发模式
    sys_safe_access_disable();
    PFIC_EnableIRQ(RTC_IRQn);
#endif
}
