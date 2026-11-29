# 固件逐段讲解（烧进去的每一行代码）

> 配套文件：`DEFENSE.md`（答辩问答）、`README.md`（工程说明）。
> 本文按**程序真实执行顺序**讲，不是按文件顺序。你可以打开 Keil/VSCode 对着行号看。
> 每个函数三件事：**它干什么 → 逐行怎么跑 → 为什么这么写（答辩怎么说）**。

---

## 0. 代码地图与阅读方法

| 文件 | 职责 | 大概行数 | 你该怎么看 |
|---|---|---|---|
| `Core/Src/main.c` | 应用逻辑：舵机驱动、调度、T4 任务、协议回调 | ~1550 | **重点**，本文 70% 篇幅在这 |
| `Core/Src/mpu6050.c` | 传感器驱动：读寄存器、零偏、倾角解算 | ~215 | 第二重点 |
| `Core/Src/protocol.c` | 帧封装、CRC8、流式解析 | ~228 | 第三重点 |
| `Core/Src/trajectory.c` | 梯形插补（T2） | ~121 | 数学部分 |
| `Core/Src/tim.c` / `i2c.c` / `usart.c` / `gpio.c` | CubeMX 生成的外设初始化 | 各 50~150 | 只需知道"配了什么" |
| `USB_DEVICE/App/usbd_cdc_if.c` | USB 虚拟串口收发 | 生成文件 | 只改了两行 |

**读代码的正确姿势**：不要从第 1 行读到最后一行。先找 `main()`，然后顺着"它调用了谁"往下钻；遇到不认识的函数再跳过去看。本文就是按这条路径写的。

---

## 1. 上电到主循环：整条链路

```
复位
 └─ HAL_Init()                      初始化 HAL、SysTick
 └─ SystemClock_Config()            8MHz → 72MHz
 └─ MX_GPIO_Init()                  引脚
 └─ MX_USART1_UART_Init()           自检打印用
 └─ MX_TIM3_Init()                  四路 PWM（PSC=71, ARR=19999）
 └─ MX_I2C1_Init()                  400kHz
 └─ MX_USB_DEVICE_Init()            虚拟串口
 └─ Proto_RegisterCallbacks()       把 5 个回调登记给协议层
 └─ Servo_InitAll()                 启动 4 路 PWM，先输出 1500µs
 └─ T0_PrintBanner()                打印工程名/时钟/复位原因
 └─ Servo_HomeAll()                 四路回 90°（只设目标）
 └─ T4_Init()                       探测传感器 + 启动零偏流程
 └─ while(1) { ... }                永不返回
```

**为什么先给 1500µs 再让舵机上电？** 舵机上电瞬间如果收到的是 500µs，会立刻甩到一端，可能撞结构。先给中位是行业惯例。

---

## 2. C 语法小抄（看代码前先认这 8 个）

| 写法 | 意思 | 在本项目里的例子 |
|---|---|---|
| `uint8_t` / `uint16_t` / `int16_t` / `uint32_t` | 无符号 8/16 位、有符号 16 位、无符号 32 位整数 | `uint8_t clamped` |
| `static`（文件内） | 这个变量/函数只在本文件可见 | `static Servo_t g_servos[4]` |
| `volatile` | 别优化我，可能被外部改/读 | `static volatile float g_rep_meas[10]` |
| `struct` + `->` | 结构体；`p->x` 等于 `(*p).x` | `s->pulse_now` |
| `&x` / `*p` | 取地址 / 解引用 | `s = &g_servos[idx]` |
| `a ? b : c` | 三目：a 真取 b，否则 c | `(step > 25) ? 25 : step` |
| `\|` `&` `~` `<<` | 按位或/与/取反/左移 | `status \|= 0x04` |
| `(void)x;` | "我知道这个参数没用"，压掉警告 | `(void)duration;` |

**位运算怎么读**：`status |= 0x04` 是"把第 2 位置 1"，不管原来是啥；`status &= ~0x04` 是"把第 2 位清 0"；`if (status & 0x04)` 是"第 2 位是不是 1"。

---

## 3. 第 1 站：时钟（`SystemClock_Config`，行 1488–1528）

**它干什么**：把 8MHz 外部晶振变成 72MHz 系统时钟，并给 USB 分出 48MHz。

**关键四行**

```c
RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;        // 8MHz × 9 = 72MHz
RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1; // AHB  = 72MHz
RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;   // APB1 = 36MHz
RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;   // APB2 = 72MHz
PeriphClkInit.UsbClockSelection  = RCC_USBCLKSOURCE_PLL_DIV1_5; // 72/1.5 = 48MHz
```

**为什么 APB1 要二分频？** F1 系列 APB1 最高只能 36MHz。但定时器有个"加倍"规则：**APB1 分频系数 ≠ 1 时，定时器时钟自动 ×2**，所以 TIM3 仍然拿到 72MHz。这就是 PSC 能取 71 的原因。

**答辩一句**：8MHz 晶振经 PLL 九倍频到 72MHz；APB1 二分频到 36MHz 给外设，但定时器时钟自动翻倍回 72MHz；USB 需要精确 48MHz，由 PLL 除 1.5 得到。

**算一下**：72MHz ÷ 72 = 1MHz（PSC=71）；1MHz ÷ 20000 = 50Hz（ARR=19999）。所以 **1 个计数 = 1µs**，这就是"CCR 直接写微秒"的由来。

---

## 4. 第 2 站：舵机驱动的 9 个函数

这是整个工程的心脏。顺序是：**角度 → 脉宽 → 目标 → 每 20ms 逼近一步 → 写寄存器**。

### 4.1 `Servo_ApplyPulse`（行 468–471）——唯一真正碰硬件的地方

```c
static void Servo_ApplyPulse(Servo_t *s, uint16_t pulse_us)
{
  __HAL_TIM_SET_COMPARE(s->htim, s->channel, pulse_us);
}
```

**逐行**：`__HAL_TIM_SET_COMPARE` 是 HAL 的宏，本质是 `TIM3->CCR1 = 1500`。写进去后，下一个 PWM 周期就按新脉宽输出。

**为什么单独抽一个函数**：全工程只有这一处写 CCR。想加死区补偿、想换定时器、想加日志，都只改这里。答辩可讲"单一出口便于审计"。

### 4.2 `Servo_AngleToPulse`（行 482–503）——角度换算脉宽

```c
us_per_deg = (pulse_max - pulse_min) / (180 - 0);   // = 2000/180 = 11.11 µs/°
pulse = 1500 + dir * (deg - 90) * us_per_deg + trim;
if (pulse < 500)  pulse = 500;
if (pulse > 2500) pulse = 2500;
return (uint16_t)(pulse + 0.5f);
```

**逐行**
1. 先把角度钳到 0~180（电气映射范围）。
2. 算比例系数：2000µs 对应 180°，每度 11.11µs。
3. 从中位 1500µs 出发，偏离 90° 多少度就加减多少。
4. `dir` 决定加还是减；`trim` 补偿舵盘齿错位。
5. 第二道闸：结果再钳到 500~2500µs。
6. `+0.5f` 是四舍五入（浮点直接截断会系统性偏小 0~1µs）。

**算三个例子（答辩可能让你现场算）**
- Q3 肘（dir=+1）下 80°：1500 + 1×(80−90)×11.11 = **1389µs**
- Q1 底座（dir=−1）下 180°：1500 + (−1)×(180−90)×11.11 = **500µs**
- Q2 肩（dir=−1）下 90°：1500 + 0 = **1500µs**

**为什么要有 dir**：舵机装反、或连杆把方向翻了，只需要改一个符号，不用改公式、不用重新布线。

### 4.3 `Servo_SetPulse`（行 510–516）——只记目标，不动手

```c
if (pulse_us < s->pulse_min) pulse_us = s->pulse_min;
if (pulse_us > s->pulse_max) pulse_us = s->pulse_max;
s->pulse_target = pulse_us;
```

**为什么不当场输出**：如果直接把 1500 改成 500，舵机会"猛甩"，电流冲击大、齿轮受罪。先记目标，让 `Servo_Task` 每 20ms 挪一小步，是"限速"的实现基础。

### 4.4 `Servo_SetJointAngle`（行 526–549）——**全工程最重要的入口**

```c
if (idx >= SERVO_COUNT) return 0;
if (g_proto_estop != 0U) return 0;                 // 急停：拒绝新目标
s = &g_servos[idx];
if (deg < s->limit_min_deg) { deg = s->limit_min_deg; clamped = 1; }
if (deg > s->limit_max_deg) { deg = s->limit_max_deg; clamped = 1; }
g_last_target_deg[idx] = deg;                      // 记录钳位后的目标
Servo_SetPulse(s, Servo_AngleToPulse(s, deg));
if (clamped) { g_limit_hit = 1; g_limit_latch = 1; }
return clamped;
```

**逐行**
1. 越界索引直接返回（防数组越界）。
2. 急停中不接受任何新目标——这是"冻结"的实现点。
3. 软限位：低于下限抬到下限，高于上限压到上限，并记 `clamped`。
4. 把**钳位后**的角度记下来，供上报用（所以上位机看到的目标角永远是安全的）。
5. 换算脉宽并设为目标。
6. 置"本拍钳位"和"锁存钳位"两个标志。

**为什么这是核心**：演示表、上位机指令、插补器、标定动作——**所有**目标都必须走这个函数。所以软限位不可能被绕过。答辩原话："单一入口保证了安全策略不可能被某条新路径绕开。"

### 4.5 `Servo_AllSettled`（行 554–564）——到位判定

```c
for (i) if (pulse_now != pulse_target) return 0;
return 1;
```

**用途**：上电回零后判断"四路都到 1500µs 了"，才允许进入演示/标定。注意它判的是**软件脉宽**到位，不是机械真到位（开环系统的局限，可以主动说出来）。

### 4.6 `Servo_Task`（行 573–598）——限速推进

```c
if (now < target) {
  step = target - now;
  now += (step > 25) ? 25 : step;
  Servo_ApplyPulse(s, now);
} else if (now > target) {
  step = now - target;
  now -= (step > 25) ? 25 : step;
  Servo_ApplyPulse(s, now);
}
```

**逐行**：每 20ms 调一次；离目标远就一次走 25µs，近了就一步走完；每走一步就写一次寄存器。

**25µs/20ms 意味着什么**：25µs ÷ 11.11µs/° ≈ 2.25°/20ms ≈ **112°/s**。比舵机空载速度慢，所以舵机永远"追得上"，不会过冲。

**答辩加分**：限速有三个作用——抑制过冲、减小四路同时启动的电流冲击、降低塑料齿轮磨损。

### 4.7 `Servo_InitAll`（行 605–614）

```c
for (i) { HAL_TIM_PWM_Start(...); Servo_ApplyPulse(&g_servos[i], 1500); }
```

启动四个通道的 PWM，并立刻给中位。**顺序**：先起 PWM 再给脉宽，避免引脚上出现未定义电平。

### 4.8 `Servo_HomeAll`（行 621–629）

```c
for (i) (void)Servo_SetJointAngle(i, g_servos[i].home_deg);
```

"回零"不是"直接跳到 90°"，而是"把目标设成 90°"，实际移动由限速完成。所以上电是缓缓走过去，不是猛甩。

### 4.9 `Servo_FreezeAll`（行 637–645）

```c
for (i) g_servos[i].pulse_target = g_servos[i].pulse_now;
```

把目标改成"当前值"，等于"不再产生新运动"，但 PWM 继续输出、舵机继续出力保持姿态。

**为什么不直接关 PWM**：关掉就失去保持力，带载的机械臂会因为重力塌下来，反而危险。答辩原话："任务书的'停止输出'我实现为'停止下发运动指令、保持当前位置'。"

---

## 5. 第 3 站：主循环调度（行 1192–1481）

**骨架**：一个死循环，里面全是"时间到没到"的判断。这叫**前后台轮询 / 时间片调度**。

```c
while (1) {
  uint32_t now = HAL_GetTick();          // 1ms 系统节拍

  if (now - g_led_tick >= 500)   { ... } // LED 1Hz
  if (now - g_servo_tick >= 20)  { ... } // 舵机推进 50Hz
  T2_Task(now);                          // 插补 200Hz（内部判断 5ms）
  T4_Task(now);                          // 传感器 50Hz（内部判断 20ms）
  T4_Print(now);                         // 打印 2Hz
  T5_ReportTask(now);                    // 上报 20Hz（内部判断 50ms）
  if (!g_homed) { 判断回零是否完成 }
  // 下面这一大段是"当前模式"的分支
}
```

**关键写法 `now - last >= period`**
为什么不用 `now >= last + period`？因为 `HAL_GetTick()` 是 32 位、约 49 天溢出一次。用**差值**判断，溢出时结果仍然正确。这是个可以主动讲的细节。

**为什么不用 `HAL_Delay`**：延时是"死等"，期间什么都不能干，会导致 PWM 更新不及时、串口丢数据。本工程全程无阻塞延时（只有初始化时 `HAL_Delay(10)` 用于传感器唤醒）。

**调度表**

| 任务 | 周期 | 频率 | 函数 |
|---|---|---|---|
| LED | 500ms | 1Hz | 主循环内联 |
| 舵机推进 | 20ms | 50Hz | `Servo_Task` |
| 插补 | 5ms | 200Hz | `T2_Task` |
| 传感器 | 20ms | 50Hz | `T4_Task` |
| 打印 | 500ms | 2Hz | `T4_Print` |
| 上报 | 50ms | 20Hz | `T5_ReportTask` |

---

## 6. 第 4 站：当前烧录的"四路往复"状态机（行 1284–1390）

**这是你现在板子里真正在跑的逻辑**（`SWEEP_TARGET=2`）。

```c
else if ((now - g_calib_tick) >= 20 && !g_manual_hold && (T4 未启用 || 校准完成))
{
  g_calib_tick = now;

  if (++g_sweep_tick_div >= 2) {          // 每 2 拍 = 40ms 推进一次
    g_sweep_tick_div = 0;

    for (i = 0; i < 4; i++) {
      g_sweep_cur[i] += g_sweep_dir[i] * 2.0f;   // 每次走 2°
      if (g_sweep_cur[i] <= g_sweep_lo[i]) {     // 到下限
        g_sweep_cur[i] = g_sweep_lo[i];
        g_sweep_dir[i] = +1;                     // 掉头向上
      } else if (g_sweep_cur[i] >= g_sweep_hi[i]) {
        g_sweep_cur[i] = g_sweep_hi[i];
        g_sweep_dir[i] = -1;                     // 掉头向下
      }
    }
  }

  for (i = 0; i < 4; i++)
    Servo_SetJointAngle(i, g_sweep_cur[i]);      // 四路都下发

  g_cur_joint = 0xFF;                            // 表示"不是单关节模式"
}
```

**逐行**
1. 时间到（20ms 一拍）且没被上位机接管，才执行。
2. `g_sweep_tick_div` 做二分频：20ms×2 = 40ms 才走一步。
3. 每步走 2°（约 22µs，远高于舵机死区，实测 ±1° 不动）。
4. 到端点就夹住并翻转方向——这就是"三角波"。
5. 四路各自独立，互不影响（Q1 的范围和 Q3 完全不同）。
6. 每路都过 `Servo_SetJointAngle`，所以软限位、急停对它同样有效。

**速度怎么算**：2° / 40ms = **50°/s**。Q1 行程 130° → 单程 2.6s。

**为什么用"当前角+方向"而不是直接算正弦**：整数步进+端点翻转最简单，且天然保证不会跑出范围；正弦需要浮点 sin，还要处理相位，没必要。

**三种模式怎么切换**（`SWEEP_TARGET`）

| 值 | 谁动 | 用途 |
|---|---|---|
| 0 | Q1/Q3/Q4，Q2 锁中位 | 三路演示 |
| 1 | 只有 Q2 | 大臂标定 + 重复定位采样 |
| 2 | 四路全动 | **当前**，整机演示 |

代码里用 `#if (SWEEP_TARGET == x)` 在编译期选分支，运行时零开销。

---

## 7. 第 5 站：T4 传感器（`mpu6050.c` + `T4_Task`）

### 7.1 `MPU6050_Probe`（mpu6050.c 行 39–67）——上电握手

```c
HAL_I2C_Mem_Read(hi2c, addr, 0x75, 1, &who, 1, 10);   // 读 WHO_AM_I
if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x98) return HAL_ERROR;
HAL_I2C_Mem_Write(hi2c, addr, 0x6B, 1, 0x00, 1, 10);  // 清 SLEEP 位唤醒
HAL_Delay(10);
HAL_I2C_Mem_Write(hi2c, addr, 0x19, 1, 0x07, 1, 10);  // 采样率 1k/(7+1)=125Hz
... CONFIG / GYRO_CONFIG / ACCEL_CONFIG 全写 0（±2g、±250°/s、DLPF 关）
```

**逐行**
1. 读身份寄存器 0x75。读不到 → NAK/超时 → 返回错误。
2. 校验 ID。**兼容 4 个值**是踩坑后的修正（见 DEFENSE 第 6 节）。
3. 写 PWR_MGMT_1 = 0 唤醒（芯片上电默认 sleep）。
4. 等 10ms 让内部振荡器稳定。
5. 配采样率、量程。量程越小分辨率越高，本工程运动慢，±2g 足够。

**答辩一句**：先读 WHO_AM_I 证明"线通了、器件在"，再配置；这样能把"接线问题"和"配置问题"分开。

### 7.2 `MPU6050_ReadRaw`（行 69–90）——一次读 14 字节

```c
HAL_I2C_Mem_Read(hi2c, addr, 0x3B, 1, buf, 14, timeout);   // 从 ACCEL_XOUT_H 起连读
raw->ax = (int16_t)((buf[0] << 8) | buf[1]);               // 大端拼接
... ay/az/temp/gx/gy/gz 依次
```

**为什么一次读 14 字节**：传感器内部地址自增，一次突发读比读 7 次快得多，也避免"两次读之间数据变了"。

**为什么是 `(buf[0]<<8) | buf[1]`**：传感器输出**高字节在前（大端）**，而 STM32 是小端，必须手动拼。

### 7.3 `MPU6050_CalibReset`（行 92–107）

把累加和、零偏、样本数清零，`ref = (0,0,1)`，`ready = 0`。`ref` 先给个默认值，防止没校准时被使用。

### 7.4 `MPU6050_CalibFeed`（行 109–147）——零偏累加

```c
if (ready) return 0;
bias_sum[0..5] += raw 的六轴;      // 累加
samples++;
if (samples < 250) return 0;       // 没到 250 拍就继续收
for (i) bias[i] = bias_sum[i] / samples;   // 求平均
norm = |bias[0..2]|;                        // 重力向量长度
ref = bias[0..2] / norm;                    // 归一化成方向
ready = 1;
```

**逐行**
1. 已经校准过就不再累加。
2. 六轴全部累加（加速度 3 个 + 陀螺 3 个）。
3. 250 拍 × 20ms = 5s，才认为样本够。
4. 除以样本数 → 平均值，就是"零偏"。
5. 把加速度零偏归一化，作为**基准重力方向** `ref`。
6. 置 `ready`，后续解算才能用。

**为什么要减零偏又要把零偏当基准**：零偏是"这块芯片在这个姿态下的读数"。减去它，读数为 0 就代表"和校准时姿态一样"。而 `ref` 就是那个姿态的重力方向，用来算"现在转了多少度"。

### 7.5 `MPU6050_TiltDeg`（行 149–196）——核心算法

```c
ax = raw->ax; ay = raw->ay; az = raw->az;      // 注意：不减零偏
norm = sqrt(ax² + ay² + az²);
cx = ax/norm; cy = ay/norm; cz = az/norm;      // 当前重力方向（单位向量）

dot = rx*cx + ry*cy + rz*cz;                   // 点积 = cosθ
crx = ry*cz - rz*cy;                           // 叉积 = sinθ 的方向
cry = rz*cx - rx*cz;
crz = rx*cy - ry*cx;
mag = sqrt(crx² + cry² + crz²);                // 叉积长度 = sinθ

return atan2(mag, dot) * 57.2958 * sign;       // 弧度 → 角度
```

**逐行**
1. 取当前加速度原始值。**故意不减零偏**——因为零偏本身就是"重力读数的偏移"，减掉反而不对；基准 `ref` 已经含了它。
2. 求模长，判断是否有效（太小说明没数据）。
3. 归一化：只保留方向，去掉"幅度"影响（晃动时幅度会变）。
4. 点积 = cosθ。
5. 叉积 = 转轴方向 × sinθ，取模长就是 sinθ。
6. `atan2(sinθ, cosθ)` 直接得到带符号的角度，值域 (−180°, 180°]。
7. 乘 57.2958 把弧度转成度，再乘方向符号。

**为什么不用单轴投影**（旧算法）：`atan2(crz, dot)` 假设"传感器的 Z 轴就是转轴"。手工贴装必然有偏差角 φ，读数会被压缩成 cos φ 倍——实测只剩 0.757。三维夹角只关心"两个方向差多少度"，与贴装朝向无关。

**为什么不用陀螺仪积分**：角速度积分会累积漂移，几分钟就偏几十度；加速度计测的是绝对重力方向，静态不漂。

**符号 `sign=-1`**：算法本身给出的是"从 ref 转到 cur"的方向，实测与指令相反，所以取反。这是一次实测定标的结果，不是猜的。

### 7.6 `T4_Task`（main.c 行 845–944）——20ms 一次的总调度

**结构**（按顺序判断）

```c
// ① 标定模式且未开自检 → 直接返回（不跑传感器，避免拖慢主循环）
// ② 没到 20ms → 返回
// ③ 读 14 字节；失败 → T4_EnterFault()，每 1s 重扫总线，返回
// ④ 之前是故障态、这次成功 → 连续 5 次成功才 T4_Recover()
// ⑤ 还没校准完 → 先做"预偏→回中→停稳"，再累加 250 拍
// ⑥ 校准完成 → 算倾角 + 一阶低通
```

**第 ⑤ 步为什么这么复杂**（这是重要修复）

```c
if (g_calib_prep < 2) {
  // prep=0：把 Q3 推到 82°（离中位 8°），消除齿轮间隙
  // prep=1：回到 90°，等 1.5s 停稳
  // 期间 return，不采样
}
```

原因：上电前小臂停在上次任意角度，如果上电立刻采样，基准就记在"歪的姿态"上，之后所有读数整体偏移——实测偏了 22°。所以必须先让机械回到确定的 90° 并停稳，再采。

**第 ⑥ 步的低通**

```c
if (!init) { filt = raw; init = 1; }     // 首拍直接赋值，避免从 0 爬升
else filt += 0.3f * (raw - filt);        // 之后每拍逼近 30%
```

`y += α(x−y)` 就是"一阶低通"。α=1 不滤波，α 越小越平滑但越滞后。0.3 是折中。

### 7.7 故障与恢复（行 652–672）

```c
T4_EnterFault():  g_mpu_fault=1; status |= (0x10|0x04); Servo_FreezeAll();
T4_Recover():     g_mpu_fault=0; status &= ~(0x10|0x04);
```

**故障时做什么**：置 bit4（I²C 失效）+ bit2（故障），冻结四路输出。最坏 20ms（读周期）+10ms（超时）=30ms 内完成，远快于判据的 1s。

**恢复为什么要求连续 5 次成功**：插回线的一瞬间可能只成功一两次又断，连续 5 次（100ms）才算真的稳了。

### 7.8 `T4_BusReset`（行 995–1030）——I²C 死锁急救

**问题**：从机读到一半被拔线，会一直拉低 SDA，硬件 I²C 的 BUSY 位永远置位，之后每次读都返回 HAL_BUSY，重试也没用。

**做法**：
1. `HAL_I2C_DeInit` 关掉外设。
2. 把 PB6/PB7 临时切成**开漏 GPIO**。
3. 手动打 **9 个 SCL 脉冲**，让从机把剩下的位吐完。
4. 补一个 STOP（SCL 高时 SDA 由低变高）。
5. 复位 I2C1 外设并重新初始化。

**答辩一句**：这是 F1 硬件 I²C 的经典缺陷，靠"软件模拟时钟解锁 + 外设复位"恢复，所以拔线再插回不用重新烧录。

---

## 8. 第 6 站：协议层（`protocol.c`）

### 8.1 `Proto_CRC8`（行 9–22）

```c
uint8_t crc = 0;
while (len--) {
  crc ^= *buf++;
  for (i = 0; i < 8; i++)
    crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : (crc << 1);
}
```

**逐行**：每字节先异或进 CRC；然后逐位处理 8 次：最高位是 1 就左移后异或多项式 0x07，否则只左移。这就是"多项式除法求余"的位运算实现。

**参数**：多项式 0x07、初值 0x00、不反射、输出不异或。和任务书示例帧对过，一致。

### 8.2 `Proto_BuildStatus`（行 25–63）——组 23 字节

```c
out[0]=0xA5; out[1]=0x10; out[2]=19;
for i in 0..3: 小端写 q_act[i]      // 8 字节
for i in 0..3: 小端写 q_tgt[i]      // 8 字节
写 pitch (2字节) + status (1字节)   // 19 字节载荷
crc = CRC8(out, 22); out[22] = crc; // 共 23 字节
```

**为什么小端**：STM32 是小端，上位机 Python 用 `<h` 解析，约定一致即可。

**一个真实 bug**：原写法 `out[idx++] = CRC8(out, idx)` 在同一表达式里既读又改 `idx`，是 C 的未定义行为（不同编译器结果不同）。改成先算 `crc` 再赋值。

### 8.3 流式状态机 `Proto_FeedBytes`（行 152–227）

USB 一次可能收到半帧、也可能收到两帧连在一起，所以必须"边收边拼"。

**5 个状态**

| 状态 | 含义 | 收到字节后 |
|---|---|---|
| 0 | 找帧头 | 是 0xA5 就进 1，否则丢掉继续找 |
| 1 | 收类型 | 存起来，进 2 |
| 2 | 收长度 | 长度 0 → 直接等 CRC；≤32 → 进 3；>32 → 非法，重新同步 |
| 3 | 收载荷 | 逐字节存，收满 len 个进 4 |
| 4 | 收 CRC | 算一遍比对，对就分派，错就整帧丢弃，回 0 |

**为什么要"长度上限 32"**：防止收到乱码把缓冲区写爆（越界写会死机）。

**为什么 CRC 错不回复**：任务书要求静默丢弃，避免"错帧→回复→又错"的死循环。

### 8.4 `Proto_Dispatch`（行 82–135）

按类型分发：0x20 解析 4 个 int16 + duration + profile 后调 `on_target`；0x21/0x22/0x23 各取 1 字节；0x24 无载荷。

**回调机制**：`protocol.c` 不知道舵机、不知道 LED，只调用函数指针。这样协议层可以单独测试，也能换一个应用而不改协议。

---

## 9. 第 7 站：USB 接入（`usbd_cdc_if.c` 行 261–270）

```c
static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  Proto_FeedBytes(Buf, *Len);                        // 收到的字节丢给状态机
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);      // 重新挂接收缓冲
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);             // 继续收下一包
  return USBD_OK;
}
```

**只加了一行**。这是"分层"的好处：USB 驱动不用知道协议长什么样。

**为什么必须重新挂缓冲**：CDC 是"一次性"接收，处理完必须重新提交，否则下一包收不到。

---

## 10. 第 8 站：T2 梯形插补（`trajectory.c`）

### 10.1 归一化进度

把一次运动看成 `u: 0 → 1`。四轴都用同一个 `u`，所以**结构上同起同停**（不需要"对齐时间"的逻辑）。

### 10.2 `Traj_Trapezoid`（行 20–50）

```c
u < ra:            s = u² / (2·ra·(1−ra))          // 加速，抛物线
ra ≤ u < 1−ra:     s = (u − ra/2) / (1−ra)         // 匀速，直线
u ≥ 1−ra:          s = 1 − (1−u)² / (2·ra·(1−ra))  // 减速，抛物线
```

**这三个式子怎么来的**：要求"起止速度为 0、加速度恒定、全程走完 1"。设加速段占 `ra`，解出来就是上面三段。可以现场验证：`u=ra` 时第一段和第二段的值相等，导数也相等（速度连续）。

**为什么速度连续很重要**：速度突变意味着无限大的加速度，机械会"顿一下"。判据要求"角速度无跳变"，这个公式天然满足。

### 10.3 `Traj_Step`（行 81–116）

```c
elapsed++;
if (elapsed >= total) { out = target; active = 0; return 1; }  // 到终点，直接给绝对值
u = elapsed / total;  s = Trapezoid(u, ra);
out[i] = start[i] + (target[i] − start[i]) * s;
```

**关键点**：每拍都从 `start` 重新算**绝对位置**，不是"上一拍 + 增量"。所以浮点误差不会累积，走 10 秒也不会"越走越偏"。

**到终点时直接赋 `target`**：避免 `s` 的浮点残差导致最后差 1µs。

### 10.4 `T2_Task`（main.c 行 1102–1126）

每 5ms 调一次，把插补结果**直接写** `pulse_now`/`pulse_target`/CCR，并且**跳过 `Servo_Task` 的限速**。

**为什么跳过限速**：插补已经规划好了速度曲线，再限速一次等于"双重限速"，会破坏同起同停。所以主循环里写了 `if (!Traj_IsBusy()) Servo_Task();`。

---

## 11. 第 9 站：条件编译宏体系

**你会看到一堆 `#if`，这是"一套代码多种形态"**：

| 宏 | 作用 | 当前值 |
|---|---|---|
| `SERVO_CALIB_MODE` | 1=标定/巡检，0=正式演示 | 1 |
| `SERVO_HOLD_CENTER_MODE` | 1=锁中位（对齿） | 1 |
| `SERVO_CENTER_SCAN` | 1=中位 5 档手动扫描 | 0 |
| `SERVO_SWEEP_MODE` | 1=往复演示 | 1 |
| `SWEEP_TARGET` | 0/1/2 = 三路/仅Q2/四路 | 2 |
| `T3_CLAMP_TEST_MODE` | 1=T3 钳位验证 | 0 |
| `T4_SELFTEST_MODE` | 1=标定模式下也跑传感器 | 0 |

**为什么要这样**：每次改宏 → 编译 → 烧录，就是换一种工作模式，不需要删代码。答辩可以说"我的固件有 4 种可切换形态，标定、对齿、演示、验证共用一套控制内核"。

**怎么读**：看到 `#if`，先找它的 `#else`/`#endif`，确认当前宏值，就知道哪段生效、哪段是死代码。

---

## 12. 全函数索引（答辩速查）

| 函数 | 一句话 | 位置 |
|---|---|---|
| `SystemClock_Config` | 8M→72M，USB 48M | main 1488 |
| `T0_PrintBanner` | 打印工程名/时钟/复位原因 | main 436 |
| `Servo_ApplyPulse` | 唯一写 CCR 的地方 | main 468 |
| `Servo_AngleToPulse` | 角度→脉宽，含 dir/trim/钳位 | main 482 |
| `Servo_SetPulse` | 只记目标 | main 510 |
| `Servo_SetJointAngle` | 软限位钳位 + 唯一入口 | main 526 |
| `Servo_AllSettled` | 四路到位判定 | main 554 |
| `Servo_Task` | 限速推进（25µs/20ms） | main 573 |
| `Servo_InitAll` | 起 PWM，给中位 | main 605 |
| `Servo_HomeAll` | 回零 | main 621 |
| `Servo_FreezeAll` | 冻结（保持姿态） | main 637 |
| `T4_EnterFault` / `T4_Recover` | 进/出故障安全态 | main 652 / 665 |
| `T4_Init` | 探测 + 启动零偏流程 | main 675 |
| `Servo_PulseToAngle` | 脉宽→角度（上报用） | main 706 |
| `Proto_StatusByte` | 组 status 字节 | main 720 |
| `T5_ReportTask` | 20Hz 上报 | main 739 |
| `Proto_OnTarget/Mode/Estop/Heartbeat/Version` | 5 个下行回调 | main 767~841 |
| `T4_Task` | 20ms 读传感器 + 安全态 | main 845 |
| `T4_Print` | 2Hz 打印目标角/实测角 | main 953 |
| `T4_BusReset` | I²C 9 脉冲解锁 | main 995 |
| `T4_ScanBus` / `T4_SelectAddr` | 扫地址、选 0x68/0x69 | main 1038 / 1060 |
| `T2_StartMoveFromDeg` / `T2_Task` | 启动/推进插补 | main 1079 / 1102 |
| `__io_putchar` | printf 底层走 USART1 | main 1538 |
| `MPU6050_Probe` | 握手 + 配置 | mpu 39 |
| `MPU6050_ReadRaw` | 一次读 14 字节 | mpu 69 |
| `MPU6050_CalibReset/Feed` | 零偏校准 | mpu 92 / 109 |
| `MPU6050_TiltDeg` | 三维夹角求倾角 | mpu 149 |
| `MPU6050_GyroBiasRemoved` | 陀螺去零偏 | mpu 198 |
| `Proto_CRC8` | 校验 | proto 9 |
| `Proto_BuildStatus` | 组 23 字节帧 | proto 25 |
| `Proto_FeedBytes` | 流式收帧状态机 | proto 152 |
| `Traj_Trapezoid/Start/Step/IsBusy` | 梯形规划 | traj 20/52/81/118 |

---

## 13. 想真正学会：动手做这 5 个练习

每个练习都很小，但做完你就"真的会了"。

**练习 1：改演示范围（体会宏的作用）**
把 `SWEEP_Q1_LO/HI` 从 20/150 改成 30/120 → 编译 → 烧录 → 看底座摆幅变小。
预期：不改任何逻辑，只改两个数字。

**练习 2：改速度（体会分频与步长）**
`SERVO_SWEEP_DEG_PER_TICK` 2.0 → 1.0，或 `TICK_DIV` 2 → 4。
预期：速度减半；注意步长太小会落进死区（<1° 可能不动）。

**练习 3：加一个状态位（体会协议扩展）**
在 `protocol.h` 加 `#define PROTO_STS_TEST 0x80`，在 `Proto_StatusByte` 里加 `status |= PROTO_STS_TEST;`。
预期：上位机收到的 status 变成 0x80|x，其他什么都不坏。

**练习 4：用 SWD 读一个变量（体会调试）**
```powershell
# 1) 查地址
& "...arm-none-eabi-nm.exe" -S -n build\Release\ec-round2-260421312.elf | Select-String "g_sweep_cur"
# 2) 读 16 字节（4 个 float）
& "...STM32_Programmer_CLI.exe" -c "port=SWD mode=HOTPLUG" -r32 0x20000194 0x10
```
预期：能看到四个 float 的十六进制，`0x42B40000` = 90.0。

**练习 5：故意让它钳位（体会两道闸）**
把 `SWEEP_Q1_HI` 改成 200（超过限位 180）→ 烧录 → 看串口日志出现"被软限位钳位"，同时 Q1 停在 180°。
预期：不报警、不越界、只是被削平。

---

## 14. "这段为什么这么写" 20 问

1. **为什么 `pulse + 0.5f`？** 四舍五入，避免浮点截断系统性偏小 1µs。
2. **为什么 `uint16_t` 存脉宽？** 500~2500 用 16 位足够，省内存。
3. **为什么用 `int16_t` 传角度？** 0.1° 单位，±3276.7°，够用且省带宽。
4. **为什么 `g_servos` 是 `static`？** 只在本文件用，避免命名冲突、便于编译器优化。
5. **为什么不用全局 `extern` 传参？** 模块间靠函数接口，改一处不牵连全局。
6. **为什么 `Servo_SetJointAngle` 返回 `uint8_t`？** 告诉调用者"是否被钳位"，日志和验证需要。
7. **为什么 `(void)Servo_SetJointAngle(...)`？** 有些地方不关心返回值，`(void)` 压掉警告。
8. **为什么状态帧用 `static uint8_t frame[]`？** USB 异步发送，函数返回后缓冲必须还有效。
9. **为什么 `CDC_Transmit_FS` 失败不管？** 忙就丢这一拍，20Hz 下一拍马上来，比阻塞等待好。
10. **为什么 `g_last_target_deg` 单独存？** 上报要"钳位后的目标"，`pulse_target` 是脉宽，不能直接反推（有 dir/trim）。
11. **为什么回零用 `home_deg` 而不是写死 90？** 以后某个关节中位不是 90 也能用。
12. **为什么 `trim_us` 是 `int16_t`？** 可能为负（往另一边补），±60µs 常见。
13. **为什么 Q1/Q2 的 dir 是 −1？** 装反了，改符号比改线简单。
14. **为什么夹爪上限 115 而不是 180？** 齿轮传动放大，>90 是夹紧方向，再大就打齿。
15. **为什么 `MPU6050_TiltDeg` 不减零偏？** 零偏是"该姿态下重力读数"，`ref` 已经包含它；减了反而把基准也减掉。
16. **为什么用 `atan2` 不用 `acos(dot)`？** `acos` 只能得 0~180°，没有符号；`atan2(sin,cos)` 带方向。
17. **为什么故障要"连续 5 次成功"才恢复？** 插回瞬间可能接触不良，防抖。
18. **为什么 I²C 超时 10ms？** 400kHz 下读 14 字节约 0.4ms，10ms 足够宽松，又远小于 1s 判据。
19. **为什么主循环不延时？** 延时期间 PWM 不更新、串口不处理，会卡顿丢帧。
20. **为什么 `now - last >= period` 不写成 `now >= last + period`？** 32 位 tick 会溢出，差值法溢出后仍正确。

---

## 15. 一句话总结每个模块

- **main.c**：把"角度"变成"脉宽"，并决定什么时候变。
- **mpu6050.c**：把"重力"变成"角度"。
- **protocol.c**：把"字节流"变成"命令"，把"状态"变成"帧"。
- **trajectory.c**：把"起点到终点"变成"每一拍的中间点"。
- **tim.c**：把"72MHz"变成"50Hz、1µs 分辨率"。
- **usbd_cdc_if.c**：把"USB 包"变成"字节流"。

记住这六句，任何一段代码你都能说出它在整条链路的哪个位置。
