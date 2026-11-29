# 双摇杆控制机械臂：实施方案（v2）

> 适用模块：双轴模拟摇杆 ×2（KY-023 / PS2 型，5 引脚：GND、+5V、VRx、VRy、SW）
> 目标板：STM32F103C8T6，现有工程 `ec-round2-260421312`
> 相对 v1 的变化：两个摇杆分开操作，**四个关节各占一个轴，不再需要按键切换关节**。

---

## 0. 结论先行

1. 两个摇杆共需要 **4 个 ADC 通道**，板子上恰好只剩 **PA1 / PA2 / PA3 / PA4**（ADC1_IN1~IN4）可用，PA5 留作备用。
2. 推荐分配：**左手摇杆 = 底座 + 大臂（大幅粗调）；右手摇杆 = 小臂 + 夹爪（小幅精调）**。
3. 仍采用**速度模式**（推杆偏移 → 角速度，松手即停），不用位置模式，原因见 3.2。
4. 两个摇杆的 `+5V` 引脚**必须接 3.3V**，不能接 5V，原因见 2.2。
5. 速度固定在 **112°/s**（每拍 25µs），因为 `SERVO_SLEW_US_PER_TICK = 25µs` 已经是现有固件的硬上限，设更快只会造成目标超前、动作顿挫。
6. 软件改动仍是"1 个新模块 + 3 处集成"，不动 CubeMX、不动 `tim.c` / `i2c.c`。
7. 为后续反复调试方便，采用 `JOYSTICK_MODE` **三档开关**（0 关闭 / 1 只读 / 2 驱动），并把四条写目标角的路径的优先级定死为"**谁最后动谁生效**"，详见第 10 节。

---

## 1. 模块原理（两个摇杆完全一样）

```
        ┌──────────────┐
 3.3V ──┤              ├── VRx  （一个电位器，左右）
 GND  ──┤   两个电位器  ├── VRy  （一个电位器，上下）
        │   + 一个按键   ├── SW   （按下导通到 GND）
        └──────────────┘
```

- **VRx / VRy**：各是一个 10kΩ 电位器分压。居中约 VCC/2，推到端点约 0V / VCC。
- **SW**：常开按键，按下把引脚拉到 GND，需 MCU 内部上拉。
- 模块**没有芯片**，输出的是模拟电压，不能接普通数字脚，必须进 ADC。

---

## 2. 接线

### 2.1 引脚分配（已核对该工程实际占用）

| 摇杆 | 引脚 | 接到 STM32 | ADC 通道 | 控制对象 |
|---|---|---|---|---|
| **左（A）** | GND | GND | — | 共地 |
| | +5V（丝印） | **3.3V** | — | 供电，勿接 5V |
| | VRx | **PA1** | ADC1_IN1 | **Q1 底座** |
| | VRy | **PA2** | ADC1_IN2 | **Q2 大臂** |
| | SW | **PB12** | — | 内部上拉，见 3.3 |
| **右（B）** | GND | GND | — | 共地 |
| | +5V（丝印） | **3.3V** | — | 供电，勿接 5V |
| | VRx | **PA3** | ADC1_IN3 | **Q3 小臂** |
| | VRy | **PA4** | ADC1_IN4 | **Q4 夹爪** |
| | SW | **PB13** | — | 内部上拉，见 3.3 |

共 8 根模拟/电源线 + 2 根按键线（按键可最后接）。

### 2.2 为什么必须 3.3V 供电

STM32 的 ADC 参考电压是 VDDA（3.3V），模拟输入不得超过 VDDA + 0.3V。若用 5V 供电，摇杆推到端点时 VRx 输出接近 5V：

- 轻则读数被内部保护二极管钳住、永远满量程，分不出方向；
- 重则经保护二极管向 VDDA 灌电流，可能损坏引脚或影响其它模拟通道。

模块丝印写 `+5V` 是给 Arduino 用的。接 3.3V 后输出范围变成 0~3.3V，正好匹配。

### 2.3 引脚冲突核对（已确认）

| 引脚 | 当前用途 | 能否用作 ADC |
|---|---|---|
| PA0 | 标定按键（上拉输入） | ❌ 已占用 |
| **PA1 / PA2 / PA3 / PA4** | **空闲** | ✅ IN1 / IN2 / IN3 / IN4 |
| PA5 | 空闲 | ✅ IN5，备用 |
| PA6 / PA7 | TIM3_CH1 / CH2（舵机） | ❌ |
| PB0 / PB1 | TIM3_CH3 / CH4（舵机） | ❌ 虽是 IN8/IN9，但被定时器占用 |
| PB6 / PB7 | I2C1 SCL/SDA | ❌ |
| PA9 / PA10 | USART1 | ❌ |
| PA11 / PA12 | USB | ❌ |
| PA13 / PA14 | SWD | ❌ |
| **PB12 / PB13** | **空闲** | ✅ 用作按键输入 |
| PC13 | LED | ❌ |

> 注意：PA4 同时是 SPI1_NSS、PA5 是 SPI1_SCK，本工程未启用 SPI1，作模拟输入无冲突。

---

## 3. 控制映射

### 3.1 双摇杆分工（推荐）

| 摇杆 | 轴 | 方向 | 关节 | 理由 |
|---|---|---|---|---|
| **左手 A** | VRx 左右 | 左右 | Q1 底座 | 底座是整机大范围回转，用非惯用手粗调 |
| | VRy 上下 | 上抬/下落 | Q2 大臂 | 大臂行程最大（50°~120°），负担整机高度 |
| **右手 B** | VRx 左右 | 左右 | Q3 小臂 | 小臂行程中等（60°~100°），精细定位 |
| | VRy 上下 | 开/合 | Q4 夹爪 | 夹爪需要最精细的控制，放在惯用手 |

左右手同时动作可以完成"边转底座边抬臂边夹取"这类复合动作，这是单摇杆方案做不到的。

### 3.2 为什么仍用速度模式，不用位置模式

| 模式 | 做法 | 问题 |
|---|---|---|
| 位置模式 | 摇杆位置 = 关节绝对角度 | 松手摇杆回中 → 机械臂猛弹回 90°，容易撞结构；且无法微调 |
| **速度模式（采用）** | 推杆偏移 = 角速度 | 松手即停、保持姿态；轻推慢走、重推快走 |

速度模式还有一个决定性优点：目标角仍走现有 `Servo_SetJointAngle()`，**软限位、急停、故障冻结、脉宽钳位全部继续生效**，不破坏 T3/T4 任何判据。

### 3.3 两个按键的用途

| 按键 | 操作 | 动作 |
|---|---|---|
| **SW-A（PB12，左手）** | 短按（<1s） | 四路回到中位 90° |
| | 长按（≥2s） | **重新标定两个摇杆的中位**（电位器长期使用后会漂） |
| **SW-B（PB13，右手）** | 按一下 | **急停**：冻结全部输出（复用 `g_proto_estop`） |
| | 再按一下 | 解除急停，恢复到冻结前的目标角 |

> SW-B 复用现有急停标志，不需要新增安全逻辑，答辩时可直接演示"外部急停按钮"。

### 3.4 速度设定

固定 **112°/s**（每拍 2.25° = 25µs）。原因：

- `SERVO_SLEW_US_PER_TICK = 25U`，即脉宽每 20ms 最多变 25µs；
- 25µs 对应 2.25°，即 112.5°/s，这已经是舵机能跟上的物理上限；
- 摇杆若给更快的速度，目标角会跑到脉宽前面，表现为"走一下停一下"，反而更差。

若确实需要更慢（精细对准），把 `JOY_MAX_DPS` 降到 **100°/s**（每拍 2°，正好在死区下沿）即可，不要低于 90°/s，否则每拍增量小于舵机死区（约 22µs），会变成爬行。

---

## 4. 软件设计

### 4.1 数据流

```
4 个 ADC 通道 → 每通道 4 次平均 → 减中位 → 死区 12% → 归一化(-1~+1)
   → × 112°/s × 0.02s → 累加到目标角 → 软限位钳位 → 现有 Servo_SetJointAngle()
```

### 4.2 模块划分

| 文件 | 职责 |
|---|---|
| `Core/Inc/joystick.h` | `Joy_Init()` / `Joy_Task(now)` / `Joy_IsEstop()` |
| `Core/Src/joystick.c` | 4 通道 ADC、中位自标定、死区、积分、双按键状态机 |

必须在根目录 `CMakeLists.txt` 的 `target_sources()` 登记 `Core/Src/joystick.c`（本工程不用通配符收源文件，漏了会 `undefined reference`）。

### 4.3 关键参数

| 参数 | 值 | 说明 |
|---|---|---|
| 采样周期 | 20ms（50Hz） | 与舵机刷新同频 |
| 每通道平均次数 | 4 | 4 通道 × 4 次 = 16 次转换 ≈ 0.1~0.3ms |
| ADC 采样时间 | 55.5 cycles | 匹配 10kΩ 源阻抗（源阻抗高，采样时间必须长） |
| ADC 时钟 | PCLK2/6 = 12MHz | 上限 14MHz |
| 死区 | 12%（±245 counts） | 抑制中位个体差异与手抖 |
| 最大角速度 | 112°/s | 与 `SLEW` 匹配 |
| 上电静默 | 1000ms | 期间读到的值直接作为中位，且不驱动 |
| 长按判定 | 2000ms | 防误触 |

### 4.4 集成点（仅 3 处）

1. `main.c` 的 `USER CODE BEGIN 2`（`Servo_InitAll()` 之后）：`Joy_Init();`
2. `main.c` 主循环（`T5_ReportTask(now);` 之后）：`Joy_Task(now);`
3. `CMakeLists.txt`：`target_sources()` 增加 `Core/Src/joystick.c`

**必须在 `Joy_Init()` 内置 `g_manual_hold = 1`**，否则四路自动往复（sweep）会和摇杆争夺目标角。

**`g_servos` / `Servo_SetJointAngle()` 目前是 `main.c` 内的 `static`**，外部文件不能直接调用。推荐在 `main.c` 增加包装接口：

```c
/* USER CODE BEGIN 4 */
void App_SetJointAngle(uint8_t idx, float deg) { (void)Servo_SetJointAngle(idx, deg); }
void App_GetLimit(uint8_t idx, float *lo, float *hi)
{
  if ((lo != NULL) && (hi != NULL)) { *lo = g_servos[idx].limit_min_deg; *hi = g_servos[idx].limit_max_deg; }
}
void App_HomeCenter(void) { /* 四路回 90°，复用现有回中逻辑 */ }
/* USER CODE END 4 */
```

### 4.5 安全设计（必须实现）

| 风险 | 措施 |
|---|---|
| 上电时摇杆不在中位，机械臂自走 | 上电 1s 内不驱动，并把首次读数记为中位 |
| 中位漂移导致静止时缓慢爬行 | 12% 死区 + 长按 SW-A 重标中位 |
| 积分饱和（推到端点后目标继续累加） | 每拍把目标角钳到 `limit_min/max_deg` |
| 摇杆线断（读到 0 或 4095） | 单通道连续两次读数为 0/4095 判为断线，该轴按中位处理 |
| 与上位机 0x20 冲突 | 摇杆写目标前检查 `g_proto_estop`；摇杆模式下以最后动作者为准 |
| 两轴同时满偏（可能是短路/断线） | 同一摇杆两轴同时 >95% 或 <-95% 时该摇杆不动作 |

---

## 5. 代码骨架

### 5.1 `joystick.h`

```c
#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdint.h>

void    Joy_Init(void);
void    Joy_Task(uint32_t now);
uint8_t Joy_IsEstop(void);   /* 1 = 摇杆急停生效 */

#endif
```

### 5.2 通道定义与中位

```c
/* 左摇杆 PA1/PA2 → Q1/Q2；右摇杆 PA3/PA4 → Q3/Q4 */
#define JOY_CH_LX   ADC_CHANNEL_1
#define JOY_CH_LY   ADC_CHANNEL_2
#define JOY_CH_RX   ADC_CHANNEL_3
#define JOY_CH_RY   ADC_CHANNEL_4

#define JOY_TICK_MS        20U
#define JOY_AVG            4U
#define JOY_DEADBAND       0.12f
#define JOY_MAX_DPS        112.0f
#define JOY_LONG_PRESS_MS  2000U
#define JOY_BOOT_SILENT_MS 1000U

static uint16_t s_mid[4]  = {2048U, 2048U, 2048U, 2048U};
static float    s_deg[4]  = {90.0f, 90.0f, 90.0f, 90.0f};
```

### 5.3 ADC 初始化

```c
void Joy_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    gpio.Pin  = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin  = GPIO_PIN_12 | GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV6);      /* 72/6 = 12MHz */

    hadc1.Instance                   = ADC1;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;  /* 单通道逐个转换 */
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = 1;
    HAL_ADC_Init(&hadc1);
    HAL_ADCEx_Calibration_Start(&hadc1);

    g_manual_hold = 1U;        /* 关键：停掉四路自动往复 */
}
```

### 5.4 采样与归一化

```c
static uint16_t Joy_ReadCh(uint32_t ch)
{
    ADC_ChannelConfTypeDef cfg = {0};

    cfg.Channel      = ch;
    cfg.Rank         = ADC_REGULAR_RANK_1;
    cfg.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
    HAL_ADC_ConfigChannel(&hadc1, &cfg);

    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 2U) != HAL_OK)
    {
        HAL_ADC_Stop(&hadc1);
        return 2048U;          /* 读失败按中位，不动作 */
    }
    uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return v;
}

static float Joy_Norm(int32_t raw, uint16_t mid)
{
    float v = (float)(raw - (int32_t)mid) / 2048.0f;
    if (v >  1.0f) v =  1.0f;
    if (v < -1.0f) v = -1.0f;

    if (v >  JOY_DEADBAND) return (v - JOY_DEADBAND) / (1.0f - JOY_DEADBAND);
    if (v < -JOY_DEADBAND) return (v + JOY_DEADBAND) / (1.0f - JOY_DEADBAND);
    return 0.0f;
}
```

### 5.5 主任务

```c
void Joy_Task(uint32_t now)
{
    uint32_t sum[4] = {0, 0, 0, 0};
    static const uint32_t ch[4] = { JOY_CH_LX, JOY_CH_LY, JOY_CH_RX, JOY_CH_RY };
    float    n[4];
    uint8_t  i;
    uint8_t  k;

    if ((now - s_tick) < JOY_TICK_MS) return;
    s_tick = now;

    for (i = 0U; i < 4U; i++)
    {
        for (k = 0U; k < JOY_AVG; k++) sum[i] += Joy_ReadCh(ch[i]);
        sum[i] /= JOY_AVG;
    }

    /* 上电静默：首次读到的位置直接当作中位，且不驱动 */
    if ((now - s_boot_tick) < JOY_BOOT_SILENT_MS)
    {
        for (i = 0U; i < 4U; i++) s_mid[i] = (uint16_t)sum[i];
        return;
    }

    for (i = 0U; i < 4U; i++) n[i] = Joy_Norm((int32_t)sum[i], s_mid[i]);

    Joy_KeyTask(now);                 /* 双按键：回中 / 重标中位 / 急停 */

    if (g_proto_estop != 0U) return;  /* 急停中不更新目标 */

    /* 断线保护：单轴满偏不动作（0 或 4095 视为断线） */
    for (i = 0U; i < 4U; i++)
    {
        if ((sum[i] <= 5U) || (sum[i] >= 4090U)) n[i] = 0.0f;
    }

    for (i = 0U; i < 4U; i++)
    {
        float lo, hi;
        s_deg[i] += n[i] * JOY_MAX_DPS * 0.02f;
        App_GetLimit(i, &lo, &hi);
        if (s_deg[i] < lo) s_deg[i] = lo;
        if (s_deg[i] > hi) s_deg[i] = hi;
        (void)App_SetJointAngle(i, s_deg[i]);
    }
}
```

### 5.6 双按键状态机

```c
static void Joy_KeyTask(uint32_t now)
{
    /* A 键：短按回中，长按重标中位 */
    uint8_t a = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET) ? 0U : 1U;

    if ((a == 0U) && (s_a_last == 1U)) { s_a_tick = now; s_a_long = 0U; }
    else if ((a == 0U) && (s_a_long == 0U) && ((now - s_a_tick) >= JOY_LONG_PRESS_MS))
    {
        s_a_long = 1U;
        for (uint8_t i = 0U; i < 4U; i++) s_mid[i] = s_raw_now[i];  /* 重标中位 */
    }
    else if ((a == 1U) && (s_a_last == 0U) && (s_a_long == 0U))
    {
        for (uint8_t i = 0U; i < 4U; i++) s_deg[i] = 90.0f;          /* 短按回中 */
    }
    s_a_last = a;

    /* B 键：翻转急停 */
    uint8_t b = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET) ? 0U : 1U;
    if ((b == 0U) && (s_b_last == 1U))
    {
        g_proto_estop = (g_proto_estop != 0U) ? 0U : 1U;
    }
    s_b_last = b;
}
```

> `s_raw_now[4]` 需在 `Joy_Task` 采样后保存原始平均值，供长按重标使用。

---

## 6. 分四步实施与验收

| 阶段 | 内容 | 验收标准 |
|---|---|---|
| **1. 只读验证** | 只接 8 根线，跑 ADC 采样，串口每 200ms 打印 4 个通道值 | 四路居中 1900~2200；推到端点 <100 或 >4000；推左摇杆只影响前两路 |
| **2. 单摇杆点动** | 只让左手摇杆控制 Q1/Q2 | 推杆平稳转动、松手停住、不越软限位 |
| **3. 四轴全部** | 接入右手摇杆与两个按键 | 四轴互不干扰；短按回中；长按重标；B 键急停冻结/恢复 |
| **4. 调参** | 死区、速度、上电静默时长 | 静止不漂、轻推可微动、无啸叫与过冲 |

每一步保留日志或视频，作为"外部手动示教输入"的留痕。

---

## 7. 风险清单

| 编号 | 风险 | 后果 | 对策 |
|---|---|---|---|
| R1 | VCC 误接 5V | ADC 过压、读数失真、可能损坏引脚 | 明确接 3.3V，接线前用万用表确认到 STM32 的 3.3V 脚 |
| R2 | 上电摇杆不在中位 | 机械臂立即朝一个方向走 | 上电 1s 静默 + 中位自标定 |
| R3 | 中位漂移 | 静止时缓慢爬行 | 12% 死区 + 长按 SW-A 重标 |
| R4 | 与四路往复冲突 | 目标角被反复覆盖、抖动 | `Joy_Init()` 置 `g_manual_hold = 1` |
| R5 | 忘记登记 CMakeLists | 链接报 `undefined reference` | `target_sources()` 加一行 |
| R6 | 直接调用 `static` 函数 | 编译失败 | 用 `App_SetJointAngle()` 包装 |
| R7 | 摇杆线松动 | 读到 0/4095，被当成满偏 | 满偏判断线、该轴按中位处理 |
| R8 | PA4 与 SPI1_NSS 复用 | 若以后启用 SPI1 会冲突 | 当前未用 SPI1；如启用需改用 PA5 |

---

## 8. 对现有验收项的影响

| 验收项 | 影响 | 说明 |
|---|---|---|
| T0 自检 | 无 | 不改时钟与串口 |
| T1 PWM | 无 | 仍走 `Servo_SetJointAngle` → 同一映射 |
| T2 插补 | 无 | 摇杆模式不触发插补分支 |
| T3 限位 | **正向** | 摇杆目标同样经软限位 + 脉宽双重钳位，可现场演示"怎么推都不越界" |
| T4 姿态 | 无 | 传感器链路不变 |
| T5a 协议 | 无 | 上报帧不变；可把急停来源放进预留位（可选） |

**结论**：属于加分项（"支持双摇杆手动示教"），不改变任何既有判据。

---

## 9. 下一步

1. 按 2.1 接 8 根线（两摇杆的 GND、3.3V、VRx、VRy），按键可最后接。
2. 接好后告知，我实现 `joystick.c/h` + `main.c` 三个包装接口 + CMake 登记，编译烧录。
3. 按第 6 节逐阶段验证，参数在 4.3 节范围内微调。

---

## 10. 调试与维护设计

> 这一节是为"后面还要反复改、反复验证"而专门设计的，所有约定都沿用本工程已有的模式开关风格。

### 10.1 一个开关，三档行为

```c
/* 摇杆总开关（与 CALIB_MODE / SWEEP_TARGET 同一风格）
 * 0 = 关闭：不初始化、不采样、不驱动，行为与加摇杆之前的固件完全一致
 * 1 = 只读：只采 ADC 并存调试变量，绝不写舵机目标——接错线也不会动
 * 2 = 驱动：四轴手动示教 */
#define JOYSTICK_MODE   1U
```

| 档位 | 机械臂动吗 | 用途 |
|---|---|---|
| **0** | 不动，恢复四路往复演示 | 验收、答辩、录视频时用，零风险 |
| **1** | **完全不动** | 接线后核对通道对应关系、量中位、看死区 |
| **2** | 摇杆控制 | 调参、示教、演示 |

集成代码也因此收敛成两行带条件编译的调用：

```c
#if (JOYSTICK_MODE != 0U)
  Joy_Init();
#endif
...
#if (JOYSTICK_MODE != 0U)
  Joy_Task(now);
#endif
```

`joystick.c` 内部整体用 `#if (JOYSTICK_MODE != 0U)` 包住实现体；`MODE=0` 时只留两个空函数，避免"未使用变量"警告。**改回 0 不需要删任何代码。**

### 10.2 两条日志通道，别搞混

| 通道 | 物理路径 | 承载内容 | 备注 |
|---|---|---|---|
| **USART1**（PA9/PA10） | `printf` → `_write` → `__io_putchar` → `HAL_UART_Transmit` | 全部调试打印，含 T0 自检 | **阻塞发送**，需外接 USB-TTL 才能看 |
| **USB CDC**（COM7） | `CDC_Transmit_FS` | 仅 0xA5 协议帧（20Hz 状态帧） | 只给上位机，**不要往里塞 printf** |

两条路互不干扰，这是现有工程的良好设计，摇杆沿用即可。

**但要注意阻塞代价**：115200 波特率下，一行 40 字节约 3.5ms，而这正好是主循环 20ms 节拍的 1/6。所以打印必须限速：

```c
/* 只读档才打印，且 200ms 一次；驱动档完全静默，正常使用零开销 */
#if (JOYSTICK_MODE == 1U)
  if ((now - s_print_tick) >= 200U)
  {
      s_print_tick = now;
      printf("[JOY] LX=%4u LY=%4u RX=%4u RY=%4u | mid %4u %4u %4u %4u\r\n",
             s_raw[0], s_raw[1], s_raw[2], s_raw[3],
             s_mid[0], s_mid[1], s_mid[2], s_mid[3]);
  }
#endif
```

### 10.3 串口经常枚举卡死，所以再给一条 SWD 路

本工程 USB CDC 反复出现 `PermissionError 31` / 枚举卡死，只靠串口调试会卡住。因此摇杆模块额外暴露一组 `volatile` 变量，任何时候都能用 SWD 直接读：

```c
/* 调试镜像：SWD 直接读，不依赖串口。名字带 joy_dbg 便于 nm 查找 */
volatile uint16_t g_joy_dbg_raw[4]  = {0};   /* ADC 原始平均值 0~4095 */
volatile uint16_t g_joy_dbg_mid[4]  = {0};   /* 当前使用的中位 */
volatile int16_t  g_joy_dbg_norm[4] = {0};   /* 归一化后 ×1000，-1000~+1000 */
volatile int16_t  g_joy_dbg_tgt[4]  = {0};   /* 当前目标角 ×10，单位 0.1° */
```

读法（与之前读 `g_servos`、`g_rep_meas` 完全一样）：

```powershell
arm-none-eabi-nm -S -n build/Release/ec-round2-260421312.elf | Select-String "g_joy_dbg"
STM32_Programmer_CLI.exe -c "port=SWD mode=HOTPLUG" -r32 0x2000xxxx 0x10
```

### 10.4 目标角优先级：谁最后动，谁生效

现在一共有四条路径会写关节目标角，必须先把优先级定死，否则以后一定出现"两个源抢目标、机械臂来回拉锯"的怪现象。

| 来源 | 触发条件 | 建议优先级 |
|---|---|---|
| T3 上电回零 `Servo_HomeAll()` | 上电一次 | 最高，执行期间其他源不写 |
| 急停 `g_proto_estop` | 协议 0x22 或 SW-B | 最高，置位后所有源都不写 |
| T2 插补 `Traj_IsBusy()` | 上位机轨迹指令 | 高，插补进行中摇杆让出 |
| 协议 0x20 目标角 | 上位机显式下发 | 中 |
| 四路往复 sweep | 演示模式自动 | 低，被 `g_manual_hold` 关掉 |
| **摇杆** | 推杆离开死区 | **"最后动作者"** |

**关键实现：摇杆静止时不写目标。** 只写 `s_deg[]` 内部积分值，只有归一化值非零（推杆真的离开死区）时才调用 `App_SetJointAngle()`。

```c
for (i = 0U; i < 4U; i++)
{
    if (n[i] == 0.0f) continue;              /* 静止：不写，让别的源生效 */
    s_deg[i] += n[i] * JOY_MAX_DPS * 0.02f;
    /* 钳位后写目标 */
}
```

这样带来三个好处：

1. 上位机下发 90° 后，手不碰摇杆，角度就稳稳保持——不会被摇杆每拍拉回自己的积分值；
2. 手一推摇杆，立刻接管，不需要切模式；
3. 松手后停在原地，不会弹回中位。

**代价**：摇杆积分值可能与实际角度不同步（比如上位机把 Q1 移到 30°，摇杆内部还记着 90°）。解决：推杆第一次离开死区前，先把 `s_deg[i]` 同步成 `Servo_PulseToAngle(i)` 的当前实际值，避免"一推就跳"。

### 10.5 参数集中，每个都写清"调大调小会怎样"

所有可调量集中在 `joystick.c` 顶部一个区块，改参数只改这一处：

```c
/* ===== 摇杆参数（全部集中在此，改这里即可） ===== */
#define JOY_MAX_DPS         112.0f   /* 最大角速度：调大→更快但目标会超前脉宽；调小→更精细，低于 90 会爬行 */
#define JOY_DEADBAND        0.12f    /* 死区：调大→更防漂但轻推无反应；调小→更灵敏但可能自己缓慢爬行 */
#define JOY_AVG             4U       /* 每通道平均次数：调大→更稳但采样更慢（4 次已够） */
#define JOY_BOOT_SILENT_MS  1000U    /* 上电静默：调大→更安全但上电后要等更久才能操作 */
#define JOY_LONG_PRESS_MS   2000U    /* 长按判定：调小→容易误触发重标中位 */
#define JOY_PRINT_MS        200U     /* 只读档打印间隔：调小→信息更多但更占主循环 */
```

### 10.6 参数"在线调"的可选做法

调死区和速度时反复编译烧录很费时间。可以把上面几个参数临时改成 `volatile` 变量，用 SWD 直接写内存改值，**当场见效、不用重烧**：

```c
static volatile float s_max_dps   = 112.0f;
static volatile float s_deadband  = 0.12f;
```

调好后把数值抄回 `#define`，恢复成常量（常量比变量省 RAM、编译期可优化）。注意 SWD 写内存**复位即丢**，只适合调试期。

### 10.7 文件边界：让 CubeMX 重新生成也不会冲掉

| 文件 | 谁维护 | 说明 |
|---|---|---|
| `Core/Src/joystick.c`、`Core/Inc/joystick.h` | **手写，不归 CubeMX** | 全部摇杆逻辑都在这里，CubeMX 不会碰 |
| `Core/Src/main.c` | CubeMX + 用户代码区 | 只在 `USER CODE BEGIN 2` / `BEGIN 3` / `BEGIN 4` 内加调用与包装函数 |
| `CMakeLists.txt` | 手写 | `target_sources()` 加一行 |

这是本项目已有的约定（`protocol.c`、`mpu6050.c`、`trajectory.c` 都是这么做的），沿用即可。

### 10.8 出问题先查哪里（排查表）

| 现象 | 最可能原因 | 先查什么 |
|---|---|---|
| 四路读数全是 0 或全是 4095 | 没供电 / 没共地 | 万用表量模块 `+5V` 脚对 GND 是否 3.3V |
| 推摇杆某个轴没反应 | 该轴没接到对应 PA 脚 | 只读档打印，逐个推，看哪一路不变 |
| 推左摇杆却动了 Q3/Q4 | PA1~PA4 顺序接反 | 对照 2.1 表，PA1 是最靠边那个 |
| 静止时机械臂缓慢往一个方向爬 | 中位偏了 / 死区太小 | 长按 SW-A 重标中位；仍漂则把死区调到 0.15 |
| 一推就冲过头、来回晃 | 速度设太高，目标超前脉宽 | 把 `JOY_MAX_DPS` 降回 112 或 100 |
| 轻推没反应，重推才动 | 死区太大或速度太低 | 降死区到 0.10；确认速度 ≥100 |
| 上电机械臂自己走 | 静默期太短或中位没记对 | 确认 `JOY_BOOT_SILENT_MS=1000`；上电时手离开摇杆 |
| 改了 `MODE=0` 还在动 | CMake 没重新编译 joystick.c | 清一次 build 目录重编 |
