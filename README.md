# CH592-THL-Sensor — BTHome 温湿度/光照广播

基于 **CH592F** 的 BLE 广播固件：读取 **AHT30**（温湿度）与 **LTR-303ALS-01**（环境光），
将测量值编码为 **BTHome v2** 服务数据，经非连接广播发出，可直接被 Home Assistant（通过
BTHome 集成 / ESPHome 代理）识别。

本工程参考 [`PIR-BTHome-CH592F`](https://github.com/Cmdmac/PIR-BTHome-CH592F) 的 BTHome 广播框架。

## 硬件连接

| 传感器 | 型号 | I2C 地址 | 引脚 |
|--------|------|----------|------|
| 温湿度 | AHT30 | `0x38` | SCL→PA12, SDA→PA11 |
| 环境光 | LTR-303ALS-01 | `0x29` (ADDR=GND) | SCL→PA12, SDA→PA11 |

I2C 总线：`PA11`(SDA) / `PA12`(SCL)，400kHz，两传感器共享同一总线。

## BTHome v2 广播载荷

广播数据 (`advertData`) 按 object id 升序排列，未加密、版本 2（UUID `0xFCD2`）：

| object id | 名称 | 格式 | 单位 | 字节 |
|-----------|------|------|------|------|
| `0x00` | packet id | uint8，每次自增 | — | 1 |
| `0x01` | battery | uint8 | % | 1 |
| `0x02` | temperature | int16 (×0.01) | °C | 2 (小端) |
| `0x03` | humidity | uint16 (×0.01) | % | 2 (小端) |
| `0x04` | illuminance | uint24 (×1) | lx | 3 (小端) |

> 设备名 `THL-Sensor` 置于 Scan Response；HA 通过 `0xFCD2` 服务数据自动发现设备。

## 工程结构

```
CH592-THL-Sensor/
├── APP/                      # 应用层（BLE 广播 + 传感器驱动）
│   ├── broadcaster.h/.c      # BTHome v2 广播应用（载荷编码 + 周期采样突发）
│   ├── broadcaster_main.c    # 主函数：BLE + I2C + 传感器初始化 + TMOS 主循环
│   ├── aht30.h/.c           # AHT30 温湿度驱动 (I2C 0x38)
│   ├── ltr303.h/.c          # LTR-303 环境光驱动 (I2C 0x29)
│   ├── app_i2c.h/.c         # I2C 主机中断驱动（来自 WCH 示例）
│   ├── adc.h/.c             # 电池电量 ADC 采样
│   ├── usb.h/.c             # USB 调试输出
│   └── i2c_uart_demo.c      # （已排除编译）原 I2C 串口打印演示，仅供参考
├── HAL/include/CONFIG.h     # BLE 配置（HAL_SLEEP 等）
├── SRC/ LIB/ Profile/       # CH592 SDK 占位目录（由 MounRiver Studio 从 SDK 填充）
├── THL_BTHome.wvproj        # 工程文件（BLE 广播工程）
├── .cproject / .template / .settings
└── README.md
```

## 编译与下载

1. 用 **MounRiver Studio** 打开本目录（识别 `THL_BTHome.wvproj`）。
2. 确认已安装 **CH592 EVT SDK**，`SRC/`、`LIB/`、`Profile/` 会被 IDE 从 SDK 链接填充
   （含 `CH59xBLE` 库、`Startup`、`StdPeriphDriver`、`Link.ld` 等）。
3. 工程已链接 `CH59xBLE` + `ISP592` 库。
4. 编译 → 通过 **WCH-Link** 烧录。

## 工作机制

- 上电：`CH59x_BLEInit()` → `HAL_Init()` → `GAPRole_BroadcasterInit()` →
  I2C 初始化 → `aht30_init()` / `ltr303_init()` → `Broadcaster_Init()`。
- 启动后先采样并发一包，随后每 `SAMPLE_MS`(默认 10s) 由 RTC 唤醒，
  重新初始化 I2C、读取温湿度/光照/电量，更新广播载荷并开射频连发 `ADV_FAST_MS`(800ms)，
  窗口结束后关射频、芯片 halt 深睡。
- 开启 `HAL_SLEEP` 时平均电流极低，适合电池（Li-ion/Li-po 3.0–4.2V）长期运行。

## 调试

- 定义宏 `THL_DEBUG` 可启用 UART1（PA8/PA9, 115200）打印每次采样值，便于首次抓 log。
- AHT30 上电需 ~80ms 测量等待，LTR-303 初始化含软复位与积分时间等待，均已在驱动内处理。

## 注意事项

- **I2C 引脚**：`app_i2c.c` 的 `i2c_app_init()` 默认把 I2C 引脚配置为 **PB14/PB15**。
  若你的原理图将 I2C 接在 **PA11/PA12**（如原理图标注），请同步修改 `i2c_app_init()`
  内的引脚复用与 `GPIOB_ModeCfg` 调用，否则传感器无法被寻址。
- 若深睡唤醒后读数异常/冻结，可将 `aht30_init()` / `ltr303_init()` 也移入每个采样周期
  （`broadcaster.c` 的 `THL_ReadAndSend` 内）以重配传感器。
- LTR-303 默认增益 `1X`、积分时间 `100ms`；弱光环境下改 `LTR303_GAIN_4X`/`8X` 可提升灵敏度。
