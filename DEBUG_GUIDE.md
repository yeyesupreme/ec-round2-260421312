# 舵机调试手册（自己动手版）

> 所有参数都在 `Core/Src/main.c` 开头的宏定义区（第 60~175 行）。
> 改完 → 编译 → 烧录 → 看效果。**断电改接线，上电只观察。**

---

## 一、四个参数，管四件事

| 参数 | 行号 | 作用 | 现在值 |
|---|---|---|---|
| `SERVO_HOME_DEG` | 94 | **中位**：上电停在哪、摆动的中心 | 90.0f |
| `SERVO_LIMIT_MIN_DEG` | 99 | **下限位**：角度不能小于它 | 0.0f |
| `SERVO_LIMIT_MAX_DEG` | 100 | **上限位**：角度不能大于它 | 180.0f |
| `SERVO_CALIB_LOW/HIGH_DEG` | 103/104 | **摆动幅度**的两端 | 89 / 91 |

> 注：103/104 只在"自动摆动模式"用；现在固件是"手动步进模式"（碰 A0 才动），
> 幅度由 `g_calib_deg` 每次减 5° 决定。

### 角度 ↔ 脉宽的换算（记住这个公式）

```
脉宽(µs) = 1500 + (角度 − 90) × 11.11
```

- 90° = 1500µs（中位）
- 0° = 500µs（下限）
- 180° = 2500µs（上限）
- **角度每变 1° = 脉宽变 11.11µs**
- **角度每变 5° = 脉宽变 55.5µs**（你碰一下 A0 的步长）

---

## 二、每个舵机的方向（`dir`）

第 170~173 行，四个 `SERVO_ENTRY` 各代表一路：

```c
SERVO_ENTRY(TIM_CHANNEL_1, +1, 0, 90.0f, 0.0f, 180.0f)  // Q1 底座 PA6
SERVO_ENTRY(TIM_CHANNEL_2, +1, 0, 90.0f, 0.0f, 180.0f)  // Q2 肩   PA7
SERVO_ENTRY(TIM_CHANNEL_3, +1, 0, 90.0f, 0.0f, 180.0f)  // Q3 肘   PB0
SERVO_ENTRY(TIM_CHANNEL_4, +1, 0, 90.0f, 0.0f, 180.0f)  // Q4 夹爪 PB1
```

`SERVO_ENTRY` 的五个参数依次是：
**通道、方向(±1)、零位微调(µs)、回零角、限位下限、限位上限**

- **方向反了**：把那个 `+1` 改成 `-1`
- **零位偏了**：把第 3 个参数 `0` 改成 `+50` 或 `-50`（单位 µs，正负各试）

---

## 三、症状 → 改哪里（对照表）

| 你看到的 | 原因 | 改什么 |
|---|---|---|
| 往一边走到底打齿 | 方向反了 | 该路 `dir` 的 `+1` 改 `-1` |
| 停在某个位置就顶着 | 中位不在行程中间 | 调 `SERVO_HOME_DEG`，或该路 `trim_us` |
| 动作幅度太大 | 幅度设置过大 | 改小 `CALIB_LOW/HIGH`（自动模式）或减小步长 |
| 一路动，其他也动 | 地线不够 / 信号串线 | **断电**查接线，不是改程序 |
| 全部抽搐 | 供电不足 | 换电源 / 改地线接法 |
| 完全不动 | 信号线没接 / 通道错 | 查接线、查 `TIM_CHANNEL_x` 对不对 |

---

## 四、自己编译 + 烧录（两种方式）

### 方式 A：VS Code（推荐，点按钮）

1. 打开工程文件夹 `C:\Users\AA\Desktop\stm32\ec-round2-260421312`
2. 底部状态栏选 **Release** 预设
3. 按 `Ctrl+Shift+B` 编译（或点 CMake 的 Build）
4. 烧录：用 STM32CubeProgrammer 打开 `build/Release/ec-round2-260421312.elf` → Download

### 方式 B：命令行（快，复制粘贴）

**编译**（在工程目录下打开终端）：

```bash
export PATH="/c/Users/AA/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin:/c/Users/AA/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/arm-none-eabi/bin:/c/Users/AA/AppData/Local/stm32cube/bundles/cmake/4.4.0+st.1/bin:/c/Users/AA/AppData/Local/stm32cube/bundles/ninja/1.13.2+st.1/bin:$PATH"
ninja -C build/Release -j1
```

**烧录**：

```bash
"C:/Users/AA/AppData/Local/stm32cube/bundles/programmer/2.23.0/bin/STM32_Programmer_CLI.exe" \
  -c port=SWD mode=UR reset=HWrst \
  -d "build/Release/ec-round2-260421312.elf" -v -rst
```

看到 `Download verified successfully` 就是成功了。

---

## 五、调试铁律（安全）

1. **改接线前必须断电**（拔 USB + 舵机电源）
2. **上电前先想清楚**：这次程序会让哪个舵机动、动多少
3. **听到打齿立刻断电**，别硬撑——塑料齿轮崩了就废
4. **一次只改一个参数**，改完看效果，别同时改三个
5. **改完先小幅度试**，确认方向对了再放大幅度
6. 改完一个关节，**记下参数**（拿纸写或用 git commit），别改完就忘

---

## 六、单独验证某一关节的技巧

如果只想让 Q4 夹爪动、其他三路完全不动：
- 把另外三路舵机的**信号线拔掉**（只留 Q4 的）
- 上电后只有 Q4 会响应
- 这样即使程序给其他三路发了信号，也没舵机执行，最安全

---

## 七、记录进度

每调好一个关节，建议做一次 git 提交：

```bash
git add -A
git commit -m "t3: 标定 Q4 夹爪 dir/限位"
```

这样万一调坏了，可以 `git checkout -- Core/Src/main.c` 回到上一个版本。
