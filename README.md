# ec-round2-260421312 · CVIR 电控二轮考核

四自由度舵机机械臂的 STM32 控制固件。本仓库按《CVIR 机甲大师 2026 电控组二轮考核任务书 V1.0》组织，
提交物包括源码、`.ioc` 工程描述、CMake 构建预设与 AI 使用记录。

## 1 环境与版本

| 项 | 版本 / 说明 |
|---|---|
| MCU | STM32F103C8T6（Cortex-M3，64 KB Flash / 20 KB RAM，LQFP48） |
| 开发板 | 通用 F103C8T6 最小系统板（"Blue Pill"），板载 PC13 LED |
| CubeMX | 6.18.1 |
| 固件包 | STM32Cube FW_F1 V1.8.7 |
| 编译器 | arm-none-eabi-gcc 14.3.1（STM32CubeCLT 随 VS Code 扩展安装） |
| CMake | 4.4.0 |
| Ninja | 1.13.2 |
| C 标准 | C17（`CMAKE_C_STANDARD 17`，见根 `CMakeLists.txt`） |
| 编译警告 | `-Wall -Wextra`，当前 Debug / Release 双预设均零警告 |
| 调试器 | ST-LINK/V2（SWD，Connect Under Reset） |

> 工具链绝对路径写在 `CMakePresets.json` 之外的 `cmake/gcc-arm-none-eabi.cmake` 中由 CubeMX 生成；
> 若本机未把 `arm-none-eabi-gcc` 加入 PATH，可通过环境变量 `CUBE_BUNDLE_PATH` 或设置 `PATH` 解决，
> 不得把本机绝对路径硬编码进预设（任务书 3.3）。

## 2 构建与烧录

````bash
# 调试构建（-O0 -g3）
cmake --preset Debug
cmake --build --preset Debug

# 发布构建（-O2），评审用的干净构建入口
cmake --preset Release
cmake --build --preset Release
````

产物：`build/<preset>/ec-round2-260421312.elf`

烧录（ST-LINK + SWD）：

````bash
STM32_Programmer_CLI.exe -c port=SWD mode=UR reset=HWrst \
  -d build/Release/ec-round2-260421312.elf -v -rst
````

或在 VS Code 中按 STM32 扩展的 Build / Debug 按钮，或直接 `F5`。

## 3 接线表

| 信号 | MCU 引脚 | 外设 | 说明 |
|---|---|---|---|
| Q1 底座 PWM | PA6 | TIM3_CH1 | 50 Hz，1 µs 分辨率 |
| Q2 肩 PWM | PA7 | TIM3_CH2 | 50 Hz，1 µs 分辨率 |
| Q3 肘 PWM | PB0 | TIM3_CH3 | 50 Hz，1 µs 分辨率 |
| Q4 夹爪 PWM | PB1 | TIM3_CH4 | 50 Hz，1 µs 分辨率 |
| MPU6050 SCL | PB6 | I2C1 | 400 kHz，硬件 I2C |
| MPU6050 SDA | PB7 | I2C1 | 400 kHz，硬件 I2C |
| USB D- / D+ | PA11 / PA12 | USB Device FS | CDC，VID/PID = 0x0483/0x5740 |
| 板载蓝灯 | PC13 | GPIO 输出 PP | 灌电流接法，**低电平点亮** |
| 按键 | PA0 | GPIO 输入，内部上拉 | 接地即按下（标定模式切关节/切档） |
| 调试串口 TX/RX | PA9 / PA10 | USART1 | 115200 8N1，`printf` 自检与调参打印 |
| SWD | PA13 / PA14 | SWDIO / SWCLK | 下载与调试 |

**供电要点**：舵机使用独立 5V 电源，STM32、舵机电源、MPU6050 三处 GND 必须共接；否则信号悬空，
表现为舵机抽搐或 I2C 读寄存器失败。

## 4 功能实现

### 4.1 T0 板级自检
上电经 USART1 打印工程名、芯片型号、各级时钟、复位原因、编译时间；PC13 蓝灯 1 Hz 非阻塞闪烁；
PA0 按键翻转 LED 并在串口打印事件；读取复位原因后立即清除复位标志。

### 4.2 T1 单轴 PWM
TIM3 四通道 50 Hz（PSC=71、ARR=19999），1 µs 分辨率，脉宽 500–2500 µs 对应 0–180°。
脉宽经 `Servo_Task()` 每 20 ms 以 25 µs/拍限速推进，阶跃无过冲；逻辑分析仪波形见 `evidence/`。

### 4.3 T2 多轴联动与插补
`trajectory.c` 实现 200 Hz 梯形插补，四轴共享进度量 u，同起同停；插补期间直接写脉宽，避免二次限速。

### 4.4 T3 标定与限位
`Servo_t` 集中承载方向 `dir`、零位微调 `trim_us`、软限位、电气行程。所有目标角经
`Servo_SetJointAngle()` 统一钳位，越界置 `g_limit_hit`；上电自动回零；提供单关节标定、
静态中位对齿、停止点扫描三种标定模式（`SERVO_CALIB_MODE` / `SERVO_HOLD_CENTER_MODE` 宏切换）。

### 4.5 T4 I2C 姿态检测
`mpu6050.c` 硬件 I2C 400 kHz 读六轴；兼容 WHO_AM_I 0x68/0x70/0x71/0x98（GY-521 常见 MPU6500
贴片实测返回 0x70）；静止 250 拍零偏校准；以重力向量三维夹角 `atan2(|ref×cur|, ref·cur)` 解算俯仰倾角
（与模块贴装朝向无关）；
读失败 20 ms 内进入故障安全态并置位 status bit2/bit4，重新接入自动恢复。

### 4.6 T5a USB CDC 数据上报
`protocol.c` 实现帧层：0xA5 帧头、CRC8（多项式 0x07）校验、状态帧 0x10 打包（19 字节载荷）、
下行指令流式解析（0x20 目标角 / 0x21 模式 / 0x22 急停 / 0x23 心跳 / 0x24 版本）。
`main.c` 以 20 Hz 通过 `CDC_Transmit_FS` 上报状态帧；急停指令在 `Servo_SetJointAngle` 入口
拦截并冻结全部输出；连续 3 s 未收到指令/心跳置位 bit5；目标角超出软限位被钳位时置位
bit6（`0x21 mode=3` 清故障时解除）。

## 5 协议实现说明

通讯协议见任务书附件一（V1.0）。实现进度：

| 模块 | 状态 | 文件 |
|---|---|---|
| CRC8（多项式 0x07） | 已实现 | `Core/Src/protocol.c` |
| 帧编解码（0xA5 帧头 + 类型 + 长度 + 载荷 + CRC） | 已实现 | `Core/Src/protocol.c` |
| 0x10 状态上报（19 字节） | 已实现 | `Core/Src/protocol.c` + `main.c` |
| 0x20 / 0x21 / 0x22 / 0x23 / 0x24 下行指令 | 已实现 | `Core/Src/protocol.c` |
| USB CDC 传输层 | 已实现 | `USB_DEVICE/App/usbd_cdc_if.c` |

CRC8 已按任务书示例帧核对：状态帧（底座 90°、肩 140°、肘 120°、夹爪 30°，pitch 12.3°，status 0x01）
打包前三字节与载荷计算得 `0xA8`，与示例一致；0x20 示例帧得 `0xAB`，一致。

设计约定（与任务书 4.2 一致）：**协议解析代码只写一份**，CDC 与 Custom HID 各自只实现
"发送一帧 / 轮询收一帧"的传输层接口，不复制解析逻辑。

### 5.1 上位机工具（`tools/`）

| 脚本 | 用途 |
|---|---|
| `tools/proto_selftest.py` | 离线自测：用任务书示例帧核对 CRC8、组帧、状态帧解析、错帧丢弃（无需硬件） |
| `tools/proto_monitor.py` | 上位机监控：实时解析 0x10 状态帧、统计帧率/最大帧间隔/CRC 错误；可下发 0x20/0x21/0x22/0x23/0x24 |
| `tools/hotplug_test.py` | 热插拔测试：测量「端口重现→首帧」的固件恢复上报延迟（判据 ≤1 s） |

````bash
python tools/proto_selftest.py                      # 离线自测，预期「全部通过」
pip install pyserial
python tools/proto_monitor.py --list                # 插上板子 USB 后查串口
python tools/proto_monitor.py --port COM5 --duration 600   # 10 分钟无丢帧统计
````

## 6 代码结构

| 文件 | 职责 |
|---|---|
| `Core/Src/main.c` | 应用层：舵机表与限速推进、回零、标定模式、T5a 上报与指令回调 |
| `Core/Src/trajectory.c` | T2 梯形插补器 |
| `Core/Src/mpu6050.c` | T4 传感器驱动、零偏校准、倾角解算、故障安全态 |
| `Core/Src/protocol.c` | T5a 帧层：CRC8、状态帧打包、下行解析状态机 |
| `USB_DEVICE/App/usbd_cdc_if.c` | CDC 传输层，接收回调喂给协议层 |

## 7 AI 使用记录

见仓库根目录 [AI.MD](AI.MD)。所有涉及 AI 辅助的提交在 commit message 末尾带 `AI:` 与 `Verified:` 行。

## 8 演示视频

待录制（验收方式另行通知后补充链接）。

## 9 采购与成本

见 `COST.md`（采购清单与实际花销，含试错与返工支出）。
