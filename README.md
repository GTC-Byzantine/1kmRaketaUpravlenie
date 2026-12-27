# 1kmRaketaUpravlenie — 1 km 探空火箭全程控制采集与遥测框架

基于 **STM32F407VET6（168 MHz HSI+PLL）** 与 **FreeRTOS V10.3.1（Cortex-M4F 硬浮点移植层）** 的 1 km 探空火箭航电基础软件框架，集成 7 类板载器件驱动、上电有源蜂鸣器自检、50 Hz 机载 SD 卡双轨黑匣子及 2 km 远距 1 Hz LoRa v2 二进制遥测。

> **⚠️ 安全边界须知**：本版本不自动启动舵机输出，也不触发火工品点火；`TIM2`（`PA0/PA1`）已配为 50 Hz（1 µs/tick）但默认未启动，`PA6/PA7` 初始化为推挽下拉低电平（栈溢出钩子亦会强制锁低）。**台架联调期间仍必须从物理上断开所有执行器和火工回路**，严禁用固件代替硬件安全隔离。

---

## 核心特性

- **FreeRTOS 双任务抢占隔离**：
  - `TelemetryTask`（优先级 3，栈 4 KB）：独占 `I2C1/2`、`USART1/2`、`I2S2`、`SDIO`、`PE2` 与上电自检期 `PA5`，每 2 ms 抢占轮询并主动让出约 95% CPU。
  - `ControlTask`（优先级 2，栈 4 KB）：独占 `TIM2`（`PA0/PA1` 舵机）、`PA6/PA7` 火工品与 `USART3`。后续同学只需在 `Core/Src/main.c` 的 `UserControl_Init()` / `UserControl_Loop()` 中编写控制律，即使出现 `HAL_Delay(6000)`、重计算或阻塞循环，也不影响后台采集、黑匣子与 LoRa 回传。
  - `TIM6`（NVIC 优先级 0）独立驱动 STM32 HAL 1 kHz 时基，把 `SysTick` 完全让给 FreeRTOS；`SensorManager_GetSnapshot()` 采用 `< 1 µs` 关中断原子拷贝防跨任务撕裂。
- **7 类传感器与执行外设全配齐（无需再修改 `.ioc`）**：
  - `I2C1` (`PB6/PB7`, 100 kHz)：GY-63（实测芯片为 **MS5607** 补偿公式）、MMC5983MA 三轴磁力计
  - `I2C2` (`PB10/PB11`, 100 kHz)：ICM-45686 六轴 IMU（小端序）、MKI225A / LPS28DFW 绝压计
  - `USART1` (`PA9/PA10`, 38400 8N1)：NEO-M9N GPS（NMEA GGA/RMC，WGS-84）
  - `USART2` (`PA2/PA3`, 9600 8N1) + `PB0` (MD0) / `PB1` (AUX)：ATK-LORA-01 透明传输
  - `I2S2` (`PB12/PB13/PB15`)：INMP441 全向麦克风（16 kHz / 24-bit DMA → PCM16）
  - `SDIO` 4-bit (`PC8..PC12`, `PD2`) + `PE2` 开关（内部上拉低有效，30 ms 消抖）：FAT16/FAT32 存储
  - `TIM2` (`PA0/PA1`)：50 Hz 舵机 PWM（1 µs/步，默认未启动）；`PA5` 有源蜂鸣器；`PA6/PA7` 火工品 1/2（下拉锁低）
- **上电有源蜂鸣器 6 项顺序自检**：依次播报 IMU → 磁力计 → MS5607 → LPS28DFW → INMP441 → NEO-M9N（区分室内待搜星与串口失联），无需电脑即可现场听声定位故障编号。
- **SD 卡双轨黑匣子**：闭合 `PE2` 同号创建不覆盖的 `RECxxxx.WAV`（16 kHz PCM16 音频）与 `LOGxxxx.BIN`（50 Hz 传感器二进制日志，16 B `RKLG` 头 + 73 B 带 CRC16 帧，每 2 s `f_sync`；麦克风异常时传感器黑匣子继续记录不中断）。
- **LoRa 遥测协议 v2（2 km 适配）**：固定 73 字节小端帧（`A5 5A | 02 | 01 | seq:u16 | 40 | payload:64B | CRC16-CCITT-FALSE`），默认 **1 Hz（73 B/s）** 适配 20 dBm @ 1.2 kbps（亦兼容出厂默认 2.4 kbps）。

---

## 目录结构

```text
1kmRaketaUpravlenie/
├── 1kmRaketaUpravlenie.ioc          # STM32CubeMX 完整配置（全外设 + TIM6 时基）
├── Core/
│   ├── Inc/                         # FreeRTOSConfig.h, sensor_data.h, acquisition_config.h 等
│   └── Src/                         # main.c (双任务/自检), acquisition_app.c, audio_recorder.c,
│                                    # blackbox_format.c, telemetry_protocol.c 及 5 颗传感器驱动
├── Drivers/                         # STM32Cube FW_F4 V1.28.3 HAL 与 CMSIS
├── Middlewares/Third_Party/FreeRTOS # FreeRTOS V10.3.1 (ARM_CM4F + heap_4)
├── docs/
│   ├── 控制框架说明.md               # 文本交接文档
│   ├── 1km探空火箭_全程控制采集与遥测框架说明.pdf  # 8 页完整交接与开发手册（含架构/帧格式/声码图）
│   └── 变更清单与旧版代码迁移指南.md  # 从早期裸机版迁移控制代码的对照清单
└── tools/
    ├── test_formats.c               # 主机侧 C 单元测试（遥测帧 / CRC16 / WAV / 黑匣子队列）
    └── decode_blackbox.py           # 零依赖 Python 脚本：LOGxxxx.BIN → CSV（自动容错断电残帧）
```

---

## 快速上手

1. **导入构建**：使用 **STM32CubeIDE** 选择 `File -> Import -> Existing Projects into Workspace`，选中本仓库根目录，直接构建即可（实测 ARM GCC 13.3 0 Error / 0 Warning，Flash 91.1 KB / RAM 75.1 KB 含 24 KB FreeRTOS 堆）。
2. **编写控制代码**：打开 `Core/Src/main.c`，直接在 `USER CODE BEGIN 0` 的 `UserControl_Init()` 与 `UserControl_Loop()` 中调用 `SensorManager_GetSnapshot(&snap)` 与 `HAL_TIM_PWM_Start(&htim2, ...)` 即可。
3. **运行离线单元测试与黑匣子解码**：
   ```bash
   gcc -std=c11 -Wall -Wextra -Werror -ICore/Inc tools/test_formats.c Core/Src/telemetry_protocol.c Core/Src/wav_format.c Core/Src/blackbox_format.c -o test_formats
   ./test_formats

   python tools/decode_blackbox.py LOG0000.BIN output.csv
   ```
4. **详细文档**：参阅 [docs/控制框架说明.md](./docs/控制框架说明.md) 与 [docs/1km探空火箭_全程控制采集与遥测框架说明.pdf](./docs/1km探空火箭_全程控制采集与遥测框架说明.pdf)。

## License

本项目遵循 [GNU General Public License v3.0](./LICENSE)。
