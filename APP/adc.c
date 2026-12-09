#include "adc.h"
#include "usb.h"
#include "CH59x_common.h"

/*********************************************************************
 * @fn      adc_conv_timeout
 * @brief   ★ 带超时的单次 ADC 转换（替代 SDK 的 ADC_ExcutSingleConver）
 *
 * 为什么必须自己包一层：
 *   SDK 的 ADC_ExcutSingleConver()（SRC/StdPeriphDriver/CH59x_adc.c:161）实现是
 *       R8_ADC_CONVERT |= RB_ADC_START;
 *       while(R8_ADC_CONVERT & RB_ADC_START);   // ← 没有超时
 *       return (R16_ADC_DATA & RB_ADC_DATA);
 *   只要 ADC 因任何原因不置位完成标志（供电跌落、基准未稳定、通道配置异常），
 *   CPU 就永久卡在这个 while —— 主循环冻结、TMOS 停摆、广播随之停掉。
 *   而正式固件每次 getBatPercent() 要连调 11 次（3 空读 + 8 平均），每 10s 一轮，
 *   命中概率不低，且现象与"固件没运行"完全一样，极难排查。
 *
 * 策略：超时后放弃本次转换，返回上一次的有效值（首次则返回 0），
 *       宁可电量显示暂时不准，也绝不让主循环卡死。
 *********************************************************************/
#define ADC_CONV_TIMEOUT_LOOPS   200000UL   /* @60MHz 约 10ms，远大于单次转换时间 */

static uint16_t s_last_adc_raw = 0;   /* 最近一次有效转换值，超时时兜底 */

static uint16_t adc_conv_timeout(void)
{
    uint32_t guard = 0;

    R8_ADC_CONVERT |= RB_ADC_START;
    while (R8_ADC_CONVERT & RB_ADC_START) {
        if (++guard > ADC_CONV_TIMEOUT_LOOPS) {
            /* 超时：放弃本次，返回上次有效值，保证调用方永远能继续往下走 */
            return s_last_adc_raw;
        }
    }
    s_last_adc_raw = (uint16_t)(R16_ADC_DATA & RB_ADC_DATA);
    return s_last_adc_raw;
}

// 获取内置测量的真实电池毫伏数 (mV)
uint16_t getInternalBatVoltage_mV() {
    // 1. 初始化内部电池采样模块
    // 官方底层已经把 VDD 电源接到了 ADC 的内置专用通道，并自动配置了 1/4 增益衰减
    ADC_InterBATSampInit();

    // 2. 延时等待内部基准LDO稳压（低压纽扣电池保命必备）
    mDelaymS(10); 

    // 3. 获取校准值 (内置测量时校准是完美的，不会受外部电阻分压的影响)
    signed short calib_val = ADC_DataCalib_Rough();

    // 4. 空读 3 次，彻底排空内部通道切换残留的杂波
    adc_conv_timeout();
    adc_conv_timeout();
    adc_conv_timeout();

    // 5. 循环采样 8 次求平均，并加入防下溢出保护
    uint32_t sum = 0;
    for(int i = 0; i < 8; i++) {
        uint16_t raw = adc_conv_timeout();
        
        // 强制转换为带符号的 32 位进行计算，过滤掉负数，绝不允许出现 42亿 的溢出乱码
        int32_t real_val = (int32_t)raw + calib_val;
        if (real_val < 0) {
            real_val = 0; 
        }
        sum += real_val;
    }
    uint16_t adcValue = sum / 8;

    // 6. 还原真实电压
    // CH592 内部量程：1.05V基准 * 4 (内部衰减倍数) = 4200mV
    // 此时不再需要乘以 1.5 的外部硬件分压补偿，直接一步到位！
    uint32_t voltage_mv = ((uint32_t)adcValue * 4200) / 4096;

    /* ★ 2026-12-09：测完立刻关掉 ADC 模拟电源。
       ADC_InterBATSampInit()（SDK）里是
           R8_ADC_CFG = RB_ADC_POWER_ON | RB_ADC_BUF_EN | (0 << 4);
       只负责上电、没有任何关闭动作。本函数每 10s 被调用一次，于是两次采样之间
       ADC 模拟块 + 输入缓冲一直通着电，这份电流会一直带到睡眠期间。
       它是"睡眠电流 900uA"（芯片 Sleep 规格仅 0.8~2.5uA）的主要嫌疑之一。
       下次采样时 ADC_InterBATSampInit() 会重新上电，故此处断电不影响功能。 */
    ADC_DisablePower();   /* R8_ADC_CFG &= ~RB_ADC_POWER_ON */

    return voltage_mv;
}

// 获取原始 ADC 采样值
uint16_t getADCValue() {
    GPIOB_ModeCfg(GPIO_Pin_14, GPIO_ModeOut_PP_5mA);
    GPIOB_ResetBits(GPIO_Pin_14);
    mDelaymS(40);
    // 1. 设置 PA13 (通道3) 为浮空输入
    GPIOA_ModeCfg(GPIO_Pin_13, GPIO_ModeIN_Floating);
    
    // 2. 初始化 ADC：时钟3.2MHz，PGA 1/4 增益 (最大量程 4.2V)
    ADC_ExtSingleChSampInit(SampleFreq_3_2, ADC_PGA_1_4);

    mDelaymS(10);

    // 4. 选择通道 3 (PA13 / AIN3)
    ADC_ChannelCfg(3);
    signed short RoughCalib_Value = ADC_DataCalib_Rough(); 
    adc_conv_timeout(); 
    adc_conv_timeout(); 
    adc_conv_timeout();

    uint32_t sum = 0;
    for(int i = 0; i < 8; i++) {
        uint16_t raw = adc_conv_timeout();
        
        // 【核心补丁2】：彻底修复 C 语言无符号整数下溢出 Bug！
        // 强制转换为带符号的 32 位进行计算，过滤掉负数，绝不允许出现 42亿 的溢出乱码
        int32_t calib_val = (int32_t)raw + RoughCalib_Value;
        if (calib_val < 0) {
            calib_val = 0; // 防下溢出底线
        }
        
        sum += calib_val; 
    }
    uint16_t adcValue = sum / 8;
    GPIOB_ModeCfg(GPIO_Pin_14, GPIO_ModeIN_Floating);
    GPIOA_ModeCfg(GPIO_Pin_13, GPIO_ModeIN_Floating);
    return adcValue;
}

uint8_t getBatPercent(void) {
    
    // 1. 获取原始的 ADC 采样值 (0~4095)
    // uint16_t adc_raw = getADCValue(); 
    
    // 2. 将 ADC 原始值换算成真实的电池毫伏 (mV)
    // 解释: ADC 增益1/4时最高测4.2V(对应4096), 但因为外部有100k+200k分压，ADC只测到了电池电压的 2/3。
    // 反推公式: V_bat = (adc_raw / 4096) * 4200 * (3 / 2) 
    // 化简得: V_bat = adc_raw * 6300 / 4096
    // 注意：必须用 uint32_t 承载，否则 adc_raw * 6300 会爆掉 16 位
    uint32_t voltage_mv = getInternalBatVoltage_mV();//((uint32_t)adc_raw * 6300) / 4096;
    
    
    // 3. 计算百分比（单调递增：2.2V=0%，3.1V=100%；高于 3.1V 一律 100%，不再出现 200% 或掉崖）
    // 内部 BAT 采样直接得到 VDD 毫伏，无需外部分压补偿。
    uint8_t battery_pct;
    if (voltage_mv >= 3100) {
        battery_pct = 100;
    }
    else if (voltage_mv <= 2200) {
        battery_pct = 0;
    }
    else {
        // 加上 (uint32_t) 强转，彻底防止乘法溢出
        battery_pct = ((uint32_t)(voltage_mv - 2200) * 100) / (3100 - 2200);
    }
    
    #ifdef DEBUG
        /* 注意：adc_raw 在上面的内部 BAT 方案里已被注释掉（该方案直接取 VDD 毫伏），
           这里若引用它会编译报错，故只打印电压与百分比。 */
        USB_Log("vol_mv=%d, percent=%d\n", voltage_mv, battery_pct);
    #endif

    return battery_pct;
}

