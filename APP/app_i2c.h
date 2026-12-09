/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_i2c.h
 * Author             : WCH
 * Version            : V1.0
 * Date               : 2022/11/04
 * Description        : 
 *********************************************************************************
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for 
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 *******************************************************************************/

#ifndef EVT_EXAM_I2C_SRC_APP_I2C_C
#define EVT_EXAM_I2C_SRC_APP_I2C_C

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define I2C_BUFFER_LENGTH   32
#define I2C_READ      1
#define I2C_WRITE     0

typedef enum {
    I2C_READY,
    I2C_MRX,  
    I2C_MTX,  
    I2C_SRX,  
    I2C_STX,  
}i2c_state_t;

typedef enum {
    I2C_NO_MEM = 1,
    I2C_STATE,
    I2C_MT_NACK,
    I2C_ARB_LOST,
    I2C_BUS_ERROR,
    I2C_OVR,
    I2C_PECERR,
    I2C_TIMEOUT,
    I2C_SMBALERT,
}i2c_error_t;

/**
 * @brief   User callback function on I2C slave transmitting.
 * 
 * @param data  Pointer to user data to transmit.
 * 
 * @param len   Pointer to user data length.
 */
typedef void (*i2c_on_slave_transmit)(uint8_t *data, uint8_t *len);

/**
 * @brief   User callback function on I2C slave received.
 * 
 * @param data  Pointer to current received data.
 * 
 * @param len  Received data length.
 */
typedef void (*i2c_on_slave_receive)(uint8_t *data, uint8_t len);

struct i2c_slave_cb {
    i2c_on_slave_transmit on_transmit;
    i2c_on_slave_receive on_receive;
};

/**
 * @brief   I2C interrupt routine initialization.
 * 
 * @param address I2C address.
 */
void i2c_app_init(uint8_t address);

/**
 * @brief   Probe whether a slave ACKs its 7-bit address (no data transferred).
 * @param   address  I2C slave 7-bit address.
 * @return  0 if the slave ACKs, -1 otherwise.
 */
int i2c_probe(uint8_t addr_7bit);

/**
 * @brief   Release SCL/SDA from the internal pull-up to floating input.
 *
 * 用途：每轮采样做完 I2C 事务、准备进睡眠窗口之前调用一次。
 * 内部上拉电阻在睡眠期间会一直挂在 VDD 上，只要线上存在任何通向 GND 的
 * 微小通路（PCB 助焊剂残留、外部下拉、器件 ESD 结构），就会变成持续的
 * 几十 uA 漏电。释放成浮空后，线的电平由外部上拉电阻决定（标准 I2C 空闲态），
 * 内部不再有任何直流通路。
 *
 * 注意：本函数【只改引脚配置】，不改变 I2C 功能 —— 下一轮采样开头
 *       i2c_app_init() 会把两根线重新配成 GPIO_ModeIN_PU，总线照常工作。
 */
void i2c_pins_float_for_sleep(void);

/**
 * @brief   I2C slave user callback function regiester.
 * 
 * @param cb    Pointer to user callback function.
 */
void i2c_slave_cb_register(struct i2c_slave_cb *cb);

/**
 * @brief   I2C master write data to slave.
 * 
 * @param addr_7bit I2C slave 7bit address.
 * @param data      Pointer to the write data.
 * @param length    Write data length.
 * @param wait      Choose to wait for the write process to end or not.
 * @param send_stop Choose to send stop or not.
 * @return          0 If successful. 
 */
int i2c_write_to(uint8_t addr_7bit, const uint8_t *data, uint8_t length,
        uint8_t wait, uint8_t send_stop);

/**
 * @brief   I2C master read data to slave
 * 
 * @param addr_7bit I2C slave 7bit address.
 * @param data      Pointer to the read data to put in. 
 * @param length    Read data length.
 * @param send_stop Choose to send stop or not
 * @param timeout   Read process timeout.
 * @return          Negative on error code otherwise indicates the actual read length.
 */
int i2c_read_from(uint8_t addr_7bit, uint8_t *data, uint8_t length,
        uint8_t send_stop, int timeout);

#ifdef __cplusplus
}
#endif

#endif /* EVT_EXAM_I2C_SRC_APP_I2C_C */
