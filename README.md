基于 **TI MSPM0G3507** 的小车嵌入式固件工程，面向 **2024 年全国大学生电子设计竞赛 H 题（自动行驶小车）**。

项目集成了 **ICM42688** 惯性测量单元与 **VQF** 6 轴四元数姿态解算、8 路模拟多路复用灰度巡线与现场白/黑校准、外部中断编码器测速与里程计、双轮速度环 + 转向/航向串级 PID 控制、**ST7735** SPI LCD 调试屏、四任务状态机（支持 `StartYaw` 基准航向锚定与里程保护），以及 **VOFA+** 实时波形监控与在线 PID 调参功能。

---

## 核心特性

- **VQF 6 轴姿态解算（`Algorithm/vqf_filter.c`、`Algorithm/imu_attitude.c`）**
  - 基于 ICM42688（±16g / ±2000 dps，50 Hz ODR，20 Hz UI 滤波 + 42 Hz 抗混叠滤波）。
  - 支持运动/静止在线陀螺仪零偏估计（小车静止待机时自动开启静止零偏估计，发车运行后自动关闭以防误估）。
  - 内置量程饱和保护与连续多圈偏航角解卷绕（`YawTotalAngle` / `YawRoundCount`）。
- **8 路灰度巡线与现场校准（`apply/GraySensor.c`）**
  - 通过单路 12 位 ADC（`ADC1_CH0`）配合 3 线模拟开关（MUX）轮询采集 8 路灰度值（每通道 8 次均值滤波）。
  - 支持按键触发的白底/黑线两点现场归一化校准，短暂丢线时自动保持上一次有效转向角。
- **闭环运动控制与安全保护（`apply/MotorControl.c`、`Task/task.c`）**
  - 左右轮编码器闭环速度环（位置式 PID）+ 灰度巡线转向环 / IMU 航向保持外环。
  - **基准航向锚定（`StartYaw`）**：任务 2/3/4 每次切换直行或斜线阶段时，基于发车初始航向角配合 `NearestSameYaw` / `NearestOppositeYaw` 计算目标航向，避免弯道出口误差累积。
  - **发车倒计时 & 急停**：选定任务后提供 1 秒倒计时（蜂鸣提示），倒计时或行驶过程中按任意键立即触发急停（`E-STOP!`）。
  - **里程保护**：离点盲区（`TASK_BLIND_DIST_CM = 15 cm`）抑制刚离点误检，单段最大里程上限（`TASK_MAX_LEG_DIST_CM = 250 cm`）防止丢线撞墙。
- **人机交互与在线调试（`modle/LCD_ST7735.c`、`apply/vofa.c`）**
  - ST7735 LCD 在待机状态下以 20 Hz 逐行增量刷新灰度掩码、偏航角、任务状态、轮速与 PWM 输出。
  - 通过串口以 20 Hz 向 VOFA+ 发送 6 通道 `JustFloat` 实时波形，并支持 11 字节协议在线修改左右轮速度环 PID 参数。
  - 通过 UART1 和 ATK-MW1268D 以 5 Hz 向电脑发送小车状态，可用[本地监视器](tools/lora_monitor.html)查看轮速曲线并导出 CSV。

---

## 1. 开发环境与工具链

- **主控芯片**：TI `MSPM0G3507`（LQFP-64，主频 80 MHz）
- **MSPM0 SDK**
- **SysConfig**
- **构建方式（二选一）**：
  - **Keil MDK（ARMCLANG V6）**：打开 `keil/M0.uvprojx`
  - **VS Code + CMake + Ninja + ARM GCC + OpenOCD**：使用 `CMakeLists.txt`、`CMakePresets.json`（`gcc` 预设）与 `openocd.cfg`（CMSIS-DAP / DAPLink SWD 烧录）建议使用方式2

---

## 2. 快速上手

### 第一步：编译与烧录

**方式 A — Keil MDK（推荐新手）**
1. 使用 Keil MDK 打开 `keil/M0.uvprojx`，选择目标 `M0`。
2. 确认工程中的 MSPM0 SDK 路径与本机一致（默认 `C:\ti\mspm0_sdk_2_10_00_04`）。
3. 按 `F7` 编译，随后点击 **Download** 下载程序。

**方式 B — CMake + ARM GCC（命令行 / VS Code）**
> CMake 优先从环境变量 `ARM_GCC_ROOT`（含 `bin` 的工具链根目录）和 `MSPM0_SDK_ROOT`（含 `source` 的 SDK 根目录）查找依赖。也可通过 `PATH` 查找 ARM GCC。请核对 `CMakePresets.json` 中的 Ninja 路径。更换工具链或 SDK 后，执行 `cmake --fresh --preset gcc` 刷新缓存。

```powershell
cmake --preset gcc
cmake --build --preset gcc
```

编译产物输出至 `build/` 目录，包含 `M0.elf`、`M0.hex` 和 `M0.bin`，可使用 OpenOCD 配合 DAPLink/CMSIS-DAP 烧录：

```powershell
openocd -f openocd.cfg -c "program build/M0.elf verify reset exit"
```

### 第二步：上电初始化与自检

上电后请保持小车**静止水平放置约 2 秒**：
- `ICM42688_Init()` 进行陀螺仪静态零偏标定（自动检查加速度与角速度抖动，最多重试 3 次）；
- `IMU_Attitude_Init()` 静止采样 50 次（约 1 秒）取平均重力方向，完成初始倾角快速对齐。

观察 ST7735 LCD 最底行（第 9 行状态栏）：
- **`IMU: OK`（绿色）**：IMU 初始化正常。
- **`IMU ERR:0xXX`（红色）**：`0x01` 表示未检测到芯片或 `WHO_AM_I` 不匹配，`0x02` 表示寄存器配置失败，请检查 `SPI0` 接线与片选引脚 `PB21`。

### 第三步：灰度传感器现场校准（建议更换场地后执行）

1. 待机状态下，**长按 K1（`PB18`）约 2 秒**，直至 LCD 状态栏显示 `CAL:WHITE K1/K3` 并蜂鸣提示。
2. 将 8 路灰度传感器全部置于**白色背景**上方，**按下 K1** 采样（过程中随时按 **K3** 可取消校准）。
3. LCD 显示 `CAL:BLACK K1/K3` 后，将传感器置于**黑线**上方，**按下 K1** 采样。
4. 等待状态栏显示 `CAL: DONE!` 并听到确认提示音，校准完成。

### 第四步：按键操作与急停

| 按键 | 引脚 | 待机状态操作 | 运行/倒计时状态操作 |
| :--- | :--- | :--- | :--- |
| **K1** | `PB18` | **单击**：启动任务 1（A → B 直线）<br>**长按（2s）**：进入灰度白/黑校准 | 立即触发急停（`E-STOP!`） |
| **K2** | `PB20` | **单击**：启动任务 2（A → B → C → D → A 一圈） | 立即触发急停（`E-STOP!`） |
| **K3** | `PB22` | **单击**：启动任务 3（A → C → B → D → A，1 圈）<br>**双击**：启动任务 4（A → C → B → D → A，4 圈） | 立即触发急停（`E-STOP!`） |

选定任务后，LCD 状态栏显示 `T* ARMING...` 并进入 **1 秒发车倒计时**（在 0.5 秒和 0 秒时蜂鸣提示），方便手扶放车。

---

## 3. 项目目录结构与调度时序

```text
diansai24H/
├── main.c                  主函数与前后台调度循环（50Hz IMU、50Hz 控制、20Hz VOFA、待机 20Hz LCD）
├── M0.syscfg               SysConfig 外设与引脚配置文件
├── ti_msp_dl_config.c/.h   SysConfig 自动生成的底层初始化代码（请勿手动修改）
├── Algorithm/              核心算法层
│   ├── vqf_filter.c/.h       VQF 6 轴四元数姿态解算与在线陀螺仪零偏估计
│   ├── imu_attitude.c/.h     IMU 姿态封装、上电重力对齐与连续多圈偏航角解卷绕
│   └── pid.c/.h              位置式 / 增量式通用 PID 控制器
├── apply/                  应用模块层
│   ├── ICM42688.c/.h         ICM42688 SPI 驱动、硬件滤波器配置与上电零偏校准
│   ├── GraySensor.c/.h       8 路 ADC 灰度采样、归一化现场校准与加权转向偏差计算
│   ├── Encoder.c/.h          编码器速度/位移解算（一阶低通滤波 + 死区清零）
│   ├── MotorControl.c/.h     双轮速度环、灰度巡线外环、航向保持外环控制
│   ├── Time.c/.h             硬件定时器中断调度标志管理
│   ├── lora_status.c/.h      UART1 单向发送小车状态给 ATK-MW1268D
│   └── vofa.c/.h             VOFA+ JustFloat 波形发送、FireWater 辅助输出与在线调参解析
├── modle/                  底层硬件驱动与公共配置
│   ├── app_config.h          [核心配置文件] PID 参数、任务速度、轮径/轮距、里程保护参数
│   ├── databyte.h            全局结构体与协议枚举定义
│   ├── headfile.h            统一头文件汇总
│   ├── Key.c/.h              三按键状态机（单击/双击/长按/连发）与任务/急停处理
│   ├── LCD_ST7735.c/.h       ST7735 SPI LCD 驱动与增量调试界面
│   ├── lcdfont.h             ASCII 及中文字库
│   ├── lora.c/.h             ATK-MW1268D 串口透传、轮询接收和 AT 指令发送
│   ├── motor.c/.h            L298N 方向与 PWM 输出驱动
│   ├── EncoderExti.c/.h      左右轮编码器上升沿外部中断计数
│   ├── Beep.c/.h / LED.c/.h  蜂鸣器与声光提示 LED 驱动
│   ├── spi.c/.h / uart.c/.h  SPI0/SPI1 与串口环形缓冲帧解析驱动
│   └── Delay.c/.h            基于 SysTick 的 millis() / micros() / 阻塞延时
├── Task/                   任务状态机层
│   └── task.c/.h             电赛 24H 题目任务 1～4 状态机实现
├── keil/                   Keil MDK 工程文件、分散加载文件与启动汇编
├── cmake/                  ARM GCC 工具链配置（arm-gcc.cmake）
├── CMakeLists.txt          CMake 构建脚本
├── CMakePresets.json       CMake 预设（gcc + Ninja）
└── openocd.cfg             OpenOCD CMSIS-DAP SWD 烧录配置
```

### 定时器与任务调度频率

| 定时源 | 硬件周期 | 实际任务频率 | 执行函数 / 功能说明 |
| :--- | :--- | :--- | :--- |
| `TIMER_0`（`TIMG0`） | 10 ms | **50 Hz**（2 分频，20 ms） | `duty_imu_50hz()`：读取 ICM42688 并更新 VQF 姿态 |
| `TIMER_1`（`TIMA1`） | 20 ms | **50 Hz**（20 ms） | `duty_50hz()`：更新蜂鸣器、编码器测速、发车倒计时、执行任务 1～4 状态机及电机 PID |
| `TIMER_2`（`TIMA0`） | 50 ms | **20 Hz**（50 ms） | `Vofa_SendJustFloat()`：向 VOFA+ 发送 6 通道速度环实时数据 |
| 主循环读取毫秒计数 | 200 ms | **5 Hz** | `LoRaStatus_Task()` 采样组帧，主循环每轮调用 `LoRa_Process()` 分批写入 UART1 |
| `SysTick` | 1 ms | **1000 Hz**（1 ms） | 提供 `millis()` / `micros()` 时基，每 20 ms 扫描一次按键（`Key_Tick()`） |
| 主循环空闲刷新 | — | **20 Hz**（50 ms） | 仅在 `Carstartflag == 0` 待机时刷新灰度传感器数据并逐行增量更新 LCD |

---

## 4. 硬件引脚分配参考

以下引脚定义均与 `M0.syscfg` 保持一致（封装：`MSPM0G3507 LQFP-64`）：

| 功能模块 | 外设实例 | 引脚分配 |
| :--- | :--- | :--- |
| **电机 PWM** | `TIMG7`（`PWM_0`） | 左轮：`PA17`（CH0），右轮：`PA18`（CH1） |
| **电机方向（L298N）** | GPIO（`Motor`） | 左轮：`PA23` / `PB25`，右轮：`PB27` / `PA24` |
| **左轮编码器（EXTI）** | GPIO（`Encoder1`） | A1（上升沿中断）：`PB23`，B1（方向）：`PB24` |
| **右轮编码器（EXTI）** | GPIO（`Encoder2`） | A2（上升沿中断）：`PA25`，B2（方向）：`PA26` |
| **8 路灰度传感器** | `ADC1_CH0` + GPIO MUX | ADC 输入：`PA15`，通道选择（AD0～AD2）：`PB13` / `PB15` / `PA16` |
| **IMU（`ICM42688`）** | `SPI0`（`SPI_0`） | SCLK：`PA12`，MOSI：`PB17`，MISO：`PB19`，CS：`PB21` |
| **ST7735 LCD** | `SPI1`（`SPI_1`） | SCLK：`PB9`，MOSI：`PB8`，CS：`PB14`，RES：`PB10`，DC：`PB11`，BL：`PB26` |
| **三按键（低电平有效）** | GPIO（`Key`） | K1：`PB18`，K2：`PB20`，K3：`PB22` |
| **LED 与蜂鸣器** | GPIO / `TIMG6`（`PWM_Buzzer`） | LED：`PB16`，蜂鸣器：`PA29` |
| **VOFA+ 调试串口** | `UART0`（`UART_2`，115200） | TX：`PA10`，RX：`PA11` |
| **通用协议串口** | `UART3`（`UART_0`，115200） | TX：`PA14`，RX：`PA13` |
| **LoRa 状态上报** | `UART1`（`UART_3`，115200） | TX `PA8`，RX `PA9` 配置保留，单向上报只接 TX |
| **预留串口** | `UART2`（`UART_1`，115200） | TX `PA21`，RX `PA22` |
| **SWD 调试接口** | `DEBUGSS` | SWCLK：`PA20`，SWDIO：`PA19` |

---

## 5. 任务状态机说明

四个任务均在 `Task/task.c` 中实现，每次过点或状态切换均伴有蜂鸣器与 LED 声光提示：

- **任务 1（`Task1`）**：A → B 航向保持直行，离点后经过 15 cm 盲区检测到黑线（`BinaryData != 0xFF`）或达到最大保护里程（250 cm）即停车。
- **任务 2（`Task2`）**：A → B 航向直行 → B → C 灰度巡线 → 连续 5 个周期全白判定到达 C 点 → 锚定 `StartYaw ± π` 沿 C → D 航向直行 → D → A 灰度巡线 → 到达 A 点停车。
- **任务 3（`Task3`）与任务 4（`Task4`）**：共用 `Task34_Run(car, lap)`（任务 3 跑 1 圈，任务 4 跑 4 圈）：
  - A → C 按斜线基准航向行驶 → C → B 灰度巡线 → 到达 B 点后基于初始 AB 轴线锚定 `B → D` 斜线航向（默认对角线偏角 `TASK34_DIAG_ANGLE = 38.66°`）→ D → A 灰度巡线 → 到达 A 点累计圈数，未满圈数时重新锚定下一圈 `A → C` 航向继续行驶。

---

## 6. 参数整定与 VOFA+ 联调

### 关键参数配置（`modle/app_config.h`）

实车调试前请优先核对以下宏定义：

- **机械与编码器参数**：`EncoderLines`（默认 `390.0f`）、`TireRadius`（默认 `6.5f` cm，请按实车核对半径/直径）、`WheelTrack`（默认 `15.0f` cm）。
- **内环速度 PID**：`BrushMotor_PID_KP / KI / KD`（默认 `10.0 / 0.8 / 5.0`，输出限幅 `1000.0`）。
- **灰度巡线转向环 PID**：`SelfTurn_PID_KP / KI / KD`（输入偏差范围约 `-30 ~ +30`）。
- **航向保持外环 PID**：`YawHold_PID_KP / KI / KD`（输入为偏航角误差，单位 **rad**）。
- **各任务速度与保护阈值**：`TASK1_SPEED`、`TASK2_STRAIGHT_SPEED`、`TASK2_TRACE_SPEED`、`TASK34_STRAIGHT_SPEED`、`TASK34_TRACE_SPEED`、`TASK_BLIND_DIST_CM`、`TASK_MAX_LEG_DIST_CM`。

### VOFA+ 波形监控与在线调参

使用 USB 转 TTL 模块连接 **`UART_2`（`PA10` TX / `PA11` RX）**，串口参数 **`115200 8N1`**：

1. **实时波形（JustFloat 协议，20 Hz）**
   在 VOFA+ 中选择 **JustFloat** 数据引擎，固件默认发送 **6 个浮点通道**：
   - `ch0` ~ `ch2`：左轮目标速度（`Left->set`）、左轮反馈速度（`Left->fdb`）、左轮 PID 输出（`Left->out`）
   - `ch3` ~ `ch5`：右轮目标速度（`Right->set`）、右轮反馈速度（`Right->fdb`）、右轮 PID 输出（`Right->out`）
   > 注：`apply/vofa.c` 中还保留了 `Vofa_SendEulerFireWater()` 与 `Vofa_SendGrayFireWater()` 两个 FireWater 文本输出辅助函数，可在需要单独调试姿态或灰度原始 ADC 时按需调用。

2. **在线修改 PID 参数（11 字节二进制帧）**
   ```text
   @ <Target> <Param> <Op> = <4-byte float (小端序)> ! #
   ```
   - `Target`：`L`（仅左轮速度环）、`R`（仅右轮速度环）、`S`（同时修改左右轮速度环）
   - `Param`：`P`（Kp）、`I`（Ki）、`D`（Kd）
   - `Op`：`1`（直接设定）、`2`（增加）、`3`（减少）
   - 合法数值范围为 `[0.0, 1000.0]`，帧超时时间为 `20 ms`，更新成功后自动调用 `PID_clear()` 清除历史积分。

---

## 7. ST7735 LCD 显示说明

| 行号 | 标签 | 显示内容说明 |
| :--- | :--- | :--- |
| 1 | `Gray:` | 8 位灰度传感器二值化掩码（十六进制，`0xFF` 为全白，`0` 位代表检测到黑线） |
| 2 | `Yaw :` | 归一化偏航角（`-180°` ~ `+180°`） |
| 3 | `YawT:` | 连续多圈累计偏航角（单位：度） |
| 4 | `Task:` | 当前任务编号 `T`、阶段状态 `S` 与已完成圈数 `L` |
| 5 | `Dyaw:` | 当前航向误差（单位：度） |
| 6 | `VL  :` | 左轮线速度（cm/s） |
| 7 | `VR  :` | 右轮线速度（cm/s） |
| 8 | `PWM :` | 左右轮电机当前 PWM 输出值 |
| 9 | *(状态栏)* | 启动自检（`IMU: OK` / `IMU ERR:0xXX`）、发车倒计时（`T* ARMING...`）、急停（`E-STOP!`）或灰度校准提示 |

---

## 8. SysConfig 与开发注意事项

- 修改引脚分配、时钟树或外设参数时，请使用 **SysConfig `1.28.0`** 编辑 `M0.syscfg` 并重新生成 `ti_msp_dl_config.c/.h`，不要直接手动修改自动生成的文件。
- `CMakeLists.txt` 中链接了 CMSIS-DSP 库（`arm_cortexM0l_math.a`）并定义了 `ARM_MATH_CM0PLUS`，便于后续扩展其他浮点信号处理算法。

## 9. LoRa 小车状态监视

### 接线与联调

准备两块 ATK-MW1268D 和一个 3.3 V 逻辑电平的 USB 转 TTL 串口。两块模块都先接好配套天线。

| 模块引脚 | 小车端模块 | 电脑端模块 |
| --- | --- | --- |
| RXD | 接 MSPM0 的 PA8（UART1 TX） | 单向接收时可不接 |
| TXD | 单向发送时可不接，PA9 留作反向通道 | 接 USB 转 TTL 的 RXD |
| MD0 | 接 GND，保持数据模式 | 接 GND，保持数据模式 |
| AUX | 本例不接 | 本例不接 |
| VCC / GND | 3.3～5 V 供电，与小车共地 | 3.3～5 V 供电，与 USB 转 TTL 共地 |

模块信号电平为 3.3 V。按厂商《ATK-MW1268D 模块用户手册》V1.0 表 1.2，5 V 供电、22 dBm 时发射电流为 140 mA，电源应留出余量。

1. 两端使用一般模式、透明传输、115200 8N1。设备地址、网络地址、信道、空中速率和密钥保持一致。建议先用两块出厂参数相同的模块，默认空中速率为 19.2 kbps。固件不会发送 AT 指令或改写模块参数。
2. 将编译好的小车固件烧录到 MSPM0G3507。上电初始化完成后，即使没发车也会上报状态。若要先排查有线连接，可将 PA8 直接接 USB 转 TTL 的 RXD 并共地，测试时断开接收模块的 TXD。
3. 用电脑版 Chrome 或 Edge 打开 [tools/lora_monitor.html](tools/lora_monitor.html)，选择与电脑端接收模块一致的波特率，点击“连接串口”，选择 USB 转 TTL 的 COM 口。也可用串口助手按 ASCII 文本查看，两者不能同时占用同一端口。
4. 电脑串口可选 9600、19200、38400、57600、91600 bps，保留 115200 bps 作为默认兼容档，固定 8N1。91600 是自定义值，需 USB 串口驱动和接收器都支持。切换时网页会重新打开原 COM 口并保留缓存。此操作只调整电脑端串口，车端 UART3、UART1 和两个 LoRa 模块的配置保持不变。

### 观察和复盘

- **壁纸**　监视器默认使用与本机 VS Code 相同的动态背景。点击标题旁的“壁纸”可切换浅色模式，浏览器允许本地存储时会记住选择。复制监视器到其他电脑时请一并带上 `tools/assets/vscode-background.gif`，保留相对目录。首次打开时若系统偏好减少动态效果，或图片加载失败，网页会使用浅色背景。
- **连接状态**　灰点表示未连接，绿点表示串口已打开，异常断开时显示红色。顶部黄色提示表示串口仍在，但已超过 1 秒没有有效帧。手动灰度校准期间主循环也会暂停上报。实时帧率按最近 1 秒内通过校验的帧数计算。
- **左右轮**　显示编码器线速度、分段位移和 PWM 占空比。位移取自编码器的 `X`，部分任务在路段切换时调用 `EncoderLengthClear()` 将其清零。车轮反向时速度和位移可为负。PWM 为定时器比较值与周期的比值，范围为 0～100%。
- **姿态角**　横滚 Roll、俯仰 Pitch 和单圈偏航 Yaw 以度显示，保留一位小数。地平仪随横滚和俯仰变化。顶栏的累计航向仍然记录连续多圈旋转。IMU 自检异常时隐藏角度。
- **最近一帧**　默认查看 `UART_0_INST` 最近收到的有效帧。左侧标签表示车端接收此帧到采样时的时间差。停更满 1 秒后变黄。选择“LoRa 原帧”可查看对应的整条 `CAR` 文本。底部统计和顶部帧率均针对 LoRa 状态上报。
- **暂停回看**　点击“暂停”定格最近 100 帧，后台仍接收并缓存数据。悬停在曲线上或聚焦后按左右键，可同时查看该帧的轮速、灰度、任务、IMU 和原始数据。点击“继续”返回最新帧。固定量程为 ±60 cm/s，超范围时可切回自动缩放。
- **异常提示**　灰度全白时标记丢线，全黑时标记过线。两者仅根据掩码判断。IMU 自检异常时徽章变红，隐藏航向读数。
- **阶段日志**　按小车上电毫秒计数记录任务、阶段或圈数变化，显示最近 200 条记录。耗时从上一条变化或首个观测帧起算，精度受采样周期和丢帧影响。断流时未观测到的中间阶段无法还原。
- **导出与清空**　页面保留最近 18000 帧，默认约一小时。CSV 包含轮速、位移、占空比、阶段耗时、三轴姿态和最新完整串口帧的编号、车端接收时间与十六进制内容。点击“清空”会清除本页缓存、统计与日志并结束暂停，保持串口连接。车端计数与最近一次接收内容仍保留。关闭页面或清空前请先导出。

### 查看 UART_0_INST 接收数据

外部设备的 TX 接小车 PA13，双方共地，使用 115200 8N1。工程的 `UART_0_INST` 对应硬件 UART3，和连接 LoRa 的 UART1 分开。使用 [modle/uart.c](modle/uart.c) 约定的二进制格式。

```text
AA 55 | LEN | DATA | SUM | BB CC
```

`LEN` 为 0～255 字节的载荷长度，`SUM` 为载荷字节和的低八位。例如用串口助手勾选 HEX 发送 `AA 55 03 01 02 03 06 BB CC`，监视器应显示完整九字节，载荷为 3 B。半帧留给下一轮解析，校验或帧尾错误的包不会替换已验证的数据。

主循环在 [apply/lora_status.c](apply/lora_status.c) 中通过 `frame_parse()` 取帧。默认每 200 ms 上报一次最新有效帧。帧号每成功解析一帧增加一次，重复展示同一帧时编号和接收时刻不变。输入快于上报时会跳过中间帧。长帧分片发送，网页在收齐前保留上一完整帧并提示进度，缺片时等下一帧起点重新同步。持续发送长帧时建议使用 115200 档，或调大 `LORA_STATUS_PERIOD_MS`。每帧最多 240 字节，5 Hz 时上限为 1200 字节/秒，超过 9600 8N1 的 960 字节/秒。

### 底层接口

[modle/databyte.h](modle/databyte.h) 定义 `LoRaPortMode`，[modle/lora.h](modle/lora.h) 声明接口，[modle/lora.c](modle/lora.c) 负责硬件 UART1。在 `SYSCFG_DL_init()` 之后调用 `LoRa_Init(LORA_PORT_DATA)`。当前工程使用 MD0 接地的透传接线，上电不改写模块参数。

| 接口 | 用法 |
| --- | --- |
| `LoRa_Send(data, len)` | 提交 1～240 字节。成功后驱动保存副本，调用方可复用原缓冲区。忙时返回 `false`，保留上一帧。 |
| `LoRa_Process()` | 每轮主循环调用。UART 暂时写不下时，下轮从原位置继续。 |
| `LoRa_TxBusy()` | 指示软件缓存及本地 UART 的发送状态。无线端是否已接收需要另行确认。 |
| `LoRa_Read(data, size)` | 可选。模块 TXD 接 PA9 后，轮询读取当前已到达的字节。返回实际字节数，调用方负责及时读取、拼帧和超时判断。 |
| `LoRa_SendAT(command)` | 仅供单独配置时使用。例如传入 `"AT+MODEL?"`，驱动自动补回车和换行。返回成功表示已提交，需继续调用 `LoRa_Process()` 并用 `LoRa_Read()` 检查应答。 |

使用 AT 接口前需暂停状态上报、接好 PA9，并将 MD0 从接地改为高电平使模块进入配置模式，再调用 `LoRa_Init(LORA_PORT_AT)`。软件模式只限制可提交的数据类型，无法改变 MD0 的实际电平。恢复透传时让 MD0 回到低电平，待模块就绪后重新初始化为 `LORA_PORT_DATA`。

### 数据格式

状态采集与组帧在 [apply/lora_status.c](apply/lora_status.c)。[modle/app_config.h](modle/app_config.h) 的 `LORA_STATUS_PERIOD_MS` 默认为 200，设为 0 并重新编译可关闭上报。低空中速率下应加大发送间隔。若上一帧仍在发送，跳过本次采样。本例只做单向上报，不接收遥控命令。

每帧以 CRLF 结束。下例是模拟输入生成的有效帧。

```text
CAR n=108 ms=704 T=2 S=3 lap=0 RUN L=35 R=34 yaw=-12 gray=E7 imu=0 XL=1234 XR=-37 PL=1000 PR=1000 A=77,-24,-120 U=1,569,0,AA550800AA55BBCC112000B7BBCC*0C
```

| 字段 | 含义 |
| --- | --- |
| `n`、`ms` | 16 位递增帧号、32 位上电毫秒数 |
| `T`、`S`、`lap` | 任务编号、阶段编号、任务圈数计数 |
| `STOP` / `WAIT` / `RUN` | 停车或待机、发车倒计时、任务运行中 |
| `L`、`R` | 两轮编码器测得的线速度，单位 cm/s，取整 |
| `yaw`、`imu` | 累计偏航角（度），IMU 初始化状态为 0 时有效，1 表示未检测到传感器，2 表示配置异常 |
| `gray` | 8 位十六进制灰度掩码，最低位为通道 0，位值 0 表示黑线 |
| `XL`、`XR` | 左右轮分段位移，单位 mm。页面和 CSV 用 cm，如 1234 表示 123.4 cm |
| `PL`、`PR` | 左右轮 PWM 千分数，用 C0、C1 比较值除以 LOAD + 1 换算，如 345 表示 34.5% |
| `A` | 横滚、俯仰、单圈偏航，单位均为 0.1°。示例为 7.7°、−2.4°、−12.0° |
| `U` | 可选。按顺序为 UART3 有效接收帧号、接收毫秒数、分片字节偏移、原始帧的十六进制片段。偏移从 0 开始，含帧头和帧尾 |
| `*HH` | 从首字符 C 到星号前一字节的逐字节异或值，以两位十六进制表示 |

监视器也能读取旧版状态帧。缺少的测量值在页面显示为“—”，在 CSV 中留空。
