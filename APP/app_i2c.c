/********************************** (C) COPYRIGHT *******************************
 * File Name          : app_i2c.c
 * Author             : WCH (adapted to software I2C)
 * Version            : V1.1
 * Date               : 2026/08/17
 * Description        : Software (bit-bang) I2C master on CH592F.
 *                      NOTE: CH592 hardware I2C is fixed to PB14/PB15 and can NOT
 *                      be remapped to PA14/PA15 (see RB_PIN_I2C in CH59x_gpio.c:
 *                      "I2C: PB14/PB15 -> PB14/PB15"). This board wires the I2C bus
 *                      to PA14(SCL)/PA15(SDA), so we drive it with GPIO bit-bang.
 *********************************************************************************
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 *******************************************************************************/

#include "app_i2c.h"
#include "CH59x_common.h"

/* ---- Pin assignment for THIS board (confirmed by user) ---- */
#define I2C_SCL_PIN   GPIO_Pin_14   /* PA14 - SCL */
#define I2C_SDA_PIN   GPIO_Pin_15   /* PA15 - SDA */

/* Approx per-edge delay. I2C is tolerant of slower clocks; this yields a
 * comfortable standard-mode (~100 kHz) bit rate on a 60 MHz core. */
#define I2C_DELAY()   do { volatile uint32_t _c = 600; while (_c--) { __asm__ volatile ("nop"); } } while (0)

/* 单次 SCL 释放后的等待上限（单位：I2C_DELAY 次数，约 40us/次）。
 * ★ 2026-12-09 修正：原值 6000，按 40us/次算，单次 SCL 拉高失败最多等 240ms。
 *   一次 aht30_read() 最坏要经历约 690 个 SCL 上升沿（触发命令 30 + 10 次读 × 66），
 *   若全部超时就是 690 × 240ms ≈ 165 秒（2.8 分钟）的【纯阻塞】。
 *   这段时间 TMOS_SystemProcess() 一次都不跑，BLE 协议栈得不到调度，广播随之停摆；
 *   而 Home Assistant 判定设备不可用的是 5 分钟无广播
 *   （components/bluetooth/const.py: UNAVAILABLE_TRACK_SECONDS = 60*5），
 *   两者量级重叠 —— 正好表现为"放久了就 unavailable、断电重启又恢复"。
 *   电池（尤其 CR2032，内阻 35~100Ω）带载后 VDD 下降、上拉变弱，
 *   SCL 上升沿变慢，最容易触发这条超时链；断电后负载撤销、电压回升，于是又能工作。
 *
 *   正常 I2C（100kHz、上拉 4.7k/10k）SCL 上升沿在 10us 内完成，
 *   100 次 = 约 4ms，已留 400 倍余量，同时能容忍较弱的电池供电上拉。
 *   即使全部超时，最坏 690 × 4ms ≈ 2.8 秒，不再拖垮 BLE 调度。 */
#define I2C_SCL_STRETCH_MAX   100

/* ---- Open-drain emulation on GPIOA ----
 * Released line  -> pin = input with pull-up  -> driven HIGH by pull-up
 * Driven line    -> pin = output, OUT bit = 0  -> driven LOW
 */
static inline void i2c_sda_high(void) { R32_PA_DIR &= ~I2C_SDA_PIN; }                 /* release -> high */
static inline void i2c_sda_low(void)  { R32_PA_OUT &= ~I2C_SDA_PIN; R32_PA_DIR |= I2C_SDA_PIN; } /* drive low */
static inline uint8_t i2c_sda_val(void) { return (R32_PA_PIN & I2C_SDA_PIN) ? 1 : 0; }

static inline void i2c_scl_low(void)  { R32_PA_OUT &= ~I2C_SCL_PIN; R32_PA_DIR |= I2C_SCL_PIN; I2C_DELAY(); }

/* Release SCL and wait until it is actually high (handles clock stretching). */
static void i2c_scl_high(void)
{
    volatile uint16_t t = 0;
    R32_PA_DIR &= ~I2C_SCL_PIN;   /* release SCL -> pull-up pulls high */
    while (!(R32_PA_PIN & I2C_SCL_PIN) && (t < I2C_SCL_STRETCH_MAX)) {
        I2C_DELAY();
        t++;
    }
}

static void i2c_start(void)
{
    i2c_scl_high();    /* ensure SCL high */
    i2c_sda_high();    /* SDA high */
    I2C_DELAY();
    i2c_sda_low();     /* SDA low while SCL high => START (or repeated START) */
    I2C_DELAY();
    i2c_scl_low();     /* SCL low */
    I2C_DELAY();
}

static void i2c_stop(void)
{
    i2c_sda_low();     /* SDA low */
    i2c_scl_high();    /* SCL high */
    I2C_DELAY();
    i2c_sda_high();    /* SDA high while SCL high => STOP */
    I2C_DELAY();
}

static void i2c_write_bit(uint8_t bit)
{
    if (bit) i2c_sda_high(); else i2c_sda_low();
    i2c_scl_high();
    i2c_scl_low();
}

static uint8_t i2c_read_bit(void)
{
    uint8_t b;
    i2c_sda_high();    /* release SDA so the slave can drive it */
    i2c_scl_high();
    b = i2c_sda_val();
    i2c_scl_low();
    return b;
}

/* Returns 0 on ACK (slave pulled SDA low), 1 on NACK. */
static uint8_t i2c_write_byte(uint8_t b)
{
    uint8_t i, ack;
    for (i = 0; i < 8; i++) {
        i2c_write_bit((b & 0x80) ? 1 : 0);
        b <<= 1;
    }
    i2c_sda_high();    /* release for ACK/NACK */
    i2c_scl_high();
    ack = i2c_sda_val();   /* 0 = ACK, 1 = NACK */
    i2c_scl_low();
    return ack;
}

/* ack = 1 -> master drives SDA low (ACK); ack = 0 -> master releases (NACK). */
static void i2c_read_byte(uint8_t *b, uint8_t ack)
{
    uint8_t i, bit;
    *b = 0;
    for (i = 0; i < 8; i++) {
        bit = i2c_read_bit();
        *b = (uint8_t)((*b << 1) | bit);
    }
    i2c_write_bit(ack ? 0 : 1);
}

/* ★★ 2026-12-09 A 项（底噪定位）：把 SCL/SDA 从"内部上拉"释放成"浮空输入"。
 *
 * 为什么：i2c_app_init() 把两根线配成 GPIO_ModeIN_PU，这个内部上拉电阻在
 *   整个 59 秒睡眠窗口里一直挂在 VDD 上。只要线上存在任何通向 GND 的微小通路
 *   （PCB 助焊剂残留、外部下拉电阻、AHT30 的 ESD 保护结构、引脚附近潮气），
 *   就会形成持续的直流漏电。沁恒官方论坛给出的经验值：内部上拉 + 外部下拉
 *   的单个 IO 漏电约 60uA，与我们实测的 100uA 底噪同一量级。
 *
 * 释放成浮空后：线电平由外部上拉电阻决定（这正是标准 I2C 空闲态 ——
 *   开漏总线本来就该由外部电阻拉高，内部上拉只是本工程的偷懒办法），
 *   内部不再有任何直流通路，漏电通道被切断。
 *
 * 安全性：只改引脚配置，不动功能。下一轮采样开头 i2c_app_init() 会重新
 *   配成 GPIO_ModeIN_PU，总线照常工作 —— 已在 THL_ReadAndSend() 的调用顺序上确认：
 *   本函数在每轮【末尾】调用，i2c_app_init() 在每轮【开头】调用。
 *
 * 前提：板上 SCL/SDA 必须有外部上拉电阻（否则总线本来就拉不高，I2C 也不可能读到数据）。
 *   若实测发现改完 I2C 读失败，说明板上没有外部上拉，本函数要改回 GPIO_ModeIN_PD
 *   或直接删掉调用。 */
void i2c_pins_float_for_sleep(void)
{
    GPIOA_ModeCfg(I2C_SCL_PIN | I2C_SDA_PIN, GPIO_ModeIN_Floating);
    R32_PA_OUT &= ~(I2C_SCL_PIN | I2C_SDA_PIN);
}

void i2c_app_init(uint8_t address)
{
    (void)address;

    /* Configure PA14(SCL)/PA15(SDA) as input-pull-up (open-drain, released = high). */
    GPIOA_ModeCfg(I2C_SCL_PIN | I2C_SDA_PIN, GPIO_ModeIN_PU);
    R32_PA_OUT &= ~(I2C_SCL_PIN | I2C_SDA_PIN);   /* ensure OUT=0 when later driven low */

    /* Bus idle: both lines released -> pulled high by the pull-ups. */
    i2c_scl_high();
    i2c_sda_high();
}

/* Probe a 7-bit address: START + (addr<<1|W) + STOP, no data byte.
 * Returns 0 if the slave ACKs its address, -1 otherwise.
 * Safe to call repeatedly (sends no payload, so it cannot disturb a slave). */
int i2c_probe(uint8_t addr_7bit)
{
    uint8_t rc;
    i2c_start();
    rc = i2c_write_byte((uint8_t)((addr_7bit << 1) | I2C_WRITE));
    i2c_stop();
    return (rc == 0) ? 0 : -1;
}

/* Slave mode is not implemented for this software master. Kept as a no-op so the
 * public header API stays compatible. */
void i2c_slave_cb_register(struct i2c_slave_cb *cb)
{
    (void)cb;
}

int i2c_write_to(uint8_t addr_7bit, const uint8_t *data, uint8_t length,
        uint8_t wait, uint8_t send_stop)
{
    uint8_t i, rc;
    (void)wait;

    if (length == 0) {
        return 0;
    }

    i2c_start();
    rc = i2c_write_byte((uint8_t)((addr_7bit << 1) | I2C_WRITE));
    if (rc != 0) {                       /* address NACK */
        if (send_stop) i2c_stop();
        return -1;
    }
    for (i = 0; i < length; i++) {
        rc = i2c_write_byte(data[i]);
        if (rc != 0) {                   /* data NACK */
            if (send_stop) i2c_stop();
            return -2;
        }
    }
    if (send_stop) {
        i2c_stop();
    }
    return 0;
}

int i2c_read_from(uint8_t addr_7bit, uint8_t *data, uint8_t length,
        uint8_t send_stop, int timeout)
{
    uint8_t i, rc;
    (void)timeout;

    if (length == 0) {
        return 0;
    }

    /* A preceding i2c_write_to(..., send_stop=false) leaves the bus started
     * (no STOP); calling i2c_start() here produces a correct repeated START. */
    i2c_start();
    rc = i2c_write_byte((uint8_t)((addr_7bit << 1) | I2C_READ));
    if (rc != 0) {                       /* address NACK */
        if (send_stop) i2c_stop();
        return -1;
    }
    for (i = 0; i < length; i++) {
        uint8_t last = (i == (uint8_t)(length - 1));
        i2c_read_byte(&data[i], last ? 0 : 1);   /* ACK all but the last byte */
    }
    if (send_stop) {
        i2c_stop();
    }
    return (int)length;
}
