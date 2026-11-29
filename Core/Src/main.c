/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"   /* T5a: CDC_Transmit_FS 状态上报 */
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>   /* T0 自检信息打印用；底层经 syscalls.c 的 _write 转到 __io_putchar */
#include "joystick.h" /* 双摇杆手动示教（JOYSTICK_MODE 决定是否参与） */
#include "mpu6050.h"    /* T4：I2C 姿态传感器驱动 */
#include "trajectory.h" /* T2：多轴联动梯形插补器 */
#include "protocol.h"   /* T5a：通信协议层 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/**
  * @brief 一路舵机的机械参数与运行状态
  * @note  把"定时器/通道/方向/零位微调/软限位/电气行程"全部收进结构体，
  *        四路之间的差异只体现在下面那张初始化表里，控制逻辑对四路完全一致。
  *        这同时是 T1「参数集中在宏/结构体」与 T3「零位、方向、软限位可配」的落点。
  */
typedef struct
{
  TIM_HandleTypeDef *htim;           /* 所属定时器句柄 */
  uint32_t           channel;        /* 通道号：TIM_CHANNEL_x */
  int8_t             dir;            /* 方向：+1 角增大则脉宽增大；-1 反向（关节装反时用） */
  int16_t            trim_us;        /* 零位微调，补偿舵盘齿对不齐，典型 ±60µs */
  float              home_deg;       /* 回零目标角（关节角，°） */
  float              limit_min_deg;  /* 软限位下限（关节角，°） */
  float              limit_max_deg;  /* 软限位上限（关节角，°） */
  uint16_t           pulse_min;      /* 舵机电气行程下限 µs */
  uint16_t           pulse_max;      /* 舵机电气行程上限 µs */
  uint16_t           pulse_target;   /* 目标脉宽 µs */
  uint16_t           pulse_now;      /* 当前已输出脉宽 µs */
} Servo_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---------- 工程标识 ---------- */
/* ---------- T5a 通信参数 ---------- */
#define PROTO_REPORT_PERIOD_MS  50U     /* 状态上报周期 20Hz（任务书 20~50Hz） */
#define PROTO_RX_TIMEOUT_MS     3000U   /* 3s 未收到指令/心跳 → status bit5 */
#define APP_NAME            "ec-round2-260421312"   /* T0 自检打印用 */
#define UART_TX_TIMEOUT_MS  10U                     /* 单字节发送超时，防止串口异常时卡死 */

/* ---------- T1 舵机参数：所有可调量集中在此段，答辩时指这里说 ---------- */
#define SERVO_PWM_FREQ_HZ      50U      /* 目标 50Hz → 周期 20ms（CubeMX: PSC=71, ARR=19999） */
#define SERVO_PULSE_MIN_US     500U     /* 行程下限脉宽 */
#define SERVO_PULSE_MAX_US     2500U    /* 行程上限脉宽 */
#define SERVO_PULSE_MID_US     1500U    /* 中位脉宽 */
#define SERVO_TICK_MS          20U      /* 刷新节拍，与 PWM 周期一致 */
#define SERVO_SLEW_US_PER_TICK 25U      /* 每拍脉宽最大变化量：限速，抑制过冲与啸叫 */
#define SERVO_DEMO_STEP_MS     1000U    /* 演示时每个姿态停留时间 */
#define TRAJ_DEMO_DURATION_MS  1200U    /* T2：一次四轴联动插补时长 */
/* 6050 缺席期间演示开关：1=演示不受 T4 故障门控（仅调试标定期使用）；
 * 正式验收必须改回 0，使 T4 断线时电机按任务书冻结。T4 安全逻辑本身不改。 */
#define T2_SENSOR_FREE_DEMO    1U

/* 角度基准：中位角与中位脉宽必须成对，线性映射的中点就落在这一组宏上 */
#define SERVO_ANGLE_MIN_DEG    0.0f     /* 与 pulse_min 对应的角度 */
#define SERVO_ANGLE_MAX_DEG    180.0f   /* 与 pulse_max 对应的角度 */
#define SERVO_ANGLE_MID_DEG    90.0f    /* 与 SERVO_PULSE_MID_US 对应的角度 */

/* ---------- 装配后模式开关（T3 标定流程用） ---------- */
/* 1 = 安全巡检模式：机械臂刚装上、零位/方向/限位尚未标定时使用。
 *     上电只回中位，随后一次只让一路在 ±10° 内小幅点动，其余保持中位，
 *     用来逐路确认接线顺序、转向与机械死点；关掉三姿态大跨度演示。
 * 0 = 正式演示模式：恢复 e870135 的三姿态演示与 45°~135° 软限位。
 * 逐路标定完成、把真实限位写回 g_servos[] 后，把本宏改成 0 重新编译烧录即可切回，
 * 其余代码一行都不用动。任务书 1.4「调试时不要让机械臂带载撞限位」即由此落实。 */
#define SERVO_CALIB_MODE       1U

/* 装配对齿模式：四路全部静态锁死在中立位（1500µs），不响应按键、不步进。
 * 用于重新调整齿轮啮合关系时让舵机保持绝对静止的中位。
 * 对齿完成后改回 0U，恢复正常单关节标定。 */
#define SERVO_HOLD_CENTER_MODE 1U

/* 中位停止点扫描：0 = 关闭，回到静态锁定中位。
 * 扫描完成后用户决定直接就位标准中位 1500µs，故关闭本模式。
 * 若日后仍需找某舵机真实停止点，改回 1U 即可重新启用 5 档手动扫描。 */
#define SERVO_CENTER_SCAN      0U

/* Q4 夹爪往复摆动测试：从中位转出接近 90° 再回到中位，循环。
 * 方向取"张开"（角度减小）：1500µs 已是闭合端，往夹紧方向转必打齿。
 * 幅度留 5° 余量（90→5，不取 0），避免顶到电气端点 500µs。
 * SWEEP_STEP_MS 为每端停留时间，给足观察齿轮啮合的时间。 */
#define SERVO_SWEEP_MODE       1U     /* 1=开启Q4夹爪单独往复90↔60(幅度30°), 其余三路锁中位; 0=走3a-hold静态中位 */

/* T4 传感器自检模式：1 = 标定模式下仍运行 T4 任务(读六轴/零偏/倾角), 舵机锁中位不动。
 * 用于 6050 贴装小臂后的安全验证——机械臂不摆动, 无打齿风险。
 * 验收完成、切正式演示(CALIB_MODE=0)后本宏自然失效。 */
#define T4_SELFTEST_MODE       0U
/* 往复目标选择：0=三路(Q1/Q3/Q4, Q2锁中位); 1=仅Q2大臂(标定采样); 2=四路全动(整机演示) */
#define SWEEP_TARGET  2U

/* T3 越界钳位验证模式：1 = 上电回零后，Q1 底座轮流下发越界目标（超上限 / 超下限），
 *     其余三路锁中位；每次钳位后的目标角、脉宽、status 字节写入 RAM，供 SWD 读取。
 *     验证判据：①被钳位到限位值 ②status bit6 置位 ③脉宽不越出 500~2500µs。
 *     验证完成后改回 0U，恢复四路往复演示。 */
#define T3_CLAMP_TEST_MODE     0U

/* T3 越界钳位在 status bit6 上报的开关。
 * 协议 V1.0 第 4.2 节规定 bit6~bit7 保留、填 0，所以正式/验收固件必须为 0。
 * 仅在复测 T3"越界被钳位且状态位置位"时临时改 1，测完改回 0，
 * 否则上位机会按协议判为状态位非法。 */
#define T3_LIMIT_BIT6_ENABLE   0U

/* 三路独立往复端点（关节角,°）：到端点自动反向，Q2大臂始终锁中位 */
#define SWEEP_Q1_LO  20.0f    /* Q1 底座: 最左 */
#define SWEEP_Q1_HI 150.0f    /* Q1 底座: 最右 */
#define SWEEP_Q3_LO  60.0f    /* Q3 小臂: 最低 */
#define SWEEP_Q3_HI 100.0f    /* Q3 小臂: 最高 */
#define SWEEP_Q4_LO  55.0f    /* Q4 夹爪: 张开端 */
#define SWEEP_Q4_HI 115.0f    /* Q4 夹爪: 闭合端(>90夹紧方向,注意打齿) */
/* Q2 大臂往复端点。
 * 2026-11-29 复测：50°↔120°（幅度 70°）时末端实测极差 5.7°，但脉宽每次精确 1944µs、
 * 零误差，说明不是控制问题而是小臂在该姿态接近水平、SG90 保持力矩不足被压下。
 * 这里改用 70°↔110°（幅度 40°，两端都不在小臂最沉重的姿态）做对照测量。 */
#define SWEEP_Q2_LO  70.0f
#define SWEEP_Q2_HI 110.0f
/* Q2 单程定位（SWEEP_TARGET=1 时生效）：
 * SWEEP_Q2_SINGLE_EN=1 时 Q2 直接走到 SWEEP_Q2_SINGLE_DEG10/10 度后静止(不往复)；
 * =0 时按 80↔100 往复。目标角单位 0.1°：0=0.0°, 500=50.0°, 1100=110.0°。 */
#define SWEEP_Q2_SINGLE_EN     0
#define SWEEP_Q2_SINGLE_DEG10  0
#define SERVO_SWEEP_DEG_PER_TICK 2.00f   /* 三路往复每步2°(~22µs,远超死区防粘滑) */
#define MPU_TILT_LPF_ALPHA     0.30f   /* 倾角读数低通系数: 滤掉陀螺仪噪声, 稳定测量 */
#define SERVO_SWEEP_TICK_DIV     2U     /* 每2拍(40ms)推进一步 => 50°/s, 三路一致 */

#define SERVO_HOME_DEG         90.0f     /* 上电回零目标角（关节角，°）= 1500µs 标准中位 */

#if (SERVO_CALIB_MODE != 0U)
  /* 标定模式限位：往复摆动需覆盖张开端 5°，下限放到 0°；上限仍收在 100°
   * 防止误往夹紧方向（>90°）转导致打齿。静态对齿时四路仍锁中位。 */
  #define SERVO_LIMIT_MIN_DEG  0.0f
  #define SERVO_LIMIT_MAX_DEG  100.0f
  /* 夹爪为齿轮组传动，角度被放大数倍，故点动幅度收到中位 ±1°，
   * 对应脉宽仅 ±11µs，先确认这个极小幅度是否仍在齿轮行程内。 */
  #define SERVO_CALIB_LOW_DEG  89.0f   /* 单路点动下端点（中位 -1°） */
  #define SERVO_CALIB_HIGH_DEG 91.0f   /* 单路点动上端点（中位 +1°） */
  #define SERVO_CALIB_STEP_MS  2000U   /* 每步停留放慢到 2s，便于看清方向 */
#else
  /* 正式模式限位：装臂后尚未逐路标定真实机械行程，先收窄到 70°~110° 保守值，
   * 确认无干涉后再放开。演示姿态 45/60/120/135 会被钳位到本区间，四路仍互不相同。 */
  #define SERVO_LIMIT_MIN_DEG  70.0f
  #define SERVO_LIMIT_MAX_DEG  110.0f
#endif

/* 板载蓝灯（PC13，灌电流接法，低电平点亮）：低电平亮、高电平灭 */
#define LED_PORT            GPIOC
#define LED_PIN             GPIO_PIN_13
#define LED_ON()            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET)  /* 拉低 = 点亮 */
#define LED_OFF()           HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET)    /* 拉高 = 熄灭 */

/* ---------- T0 判据：LED 1 Hz 闪烁 + 按键翻转 LED ----------
 * 上电默认 1 Hz 闪烁（半周期 500 ms）；每按一次 PA0 循环切换三种状态：
 *   闪烁 → 常亮 → 常灭 → 闪烁 …
 * 为什么不做成"按一下灭、再按一下亮"：闪烁状态下灯本来就一半亮一半灭，
 * 单次翻转在视觉上看不出变化，评委按了会觉得按键没反应。
 * 三态切换保证每次按下都有肉眼可辨的变化，且"常亮""常灭"覆盖了对"翻转"的两种理解。 */
#define LED_MODE_BLINK      0U   /* 1 Hz 闪烁（上电默认，判据一） */
#define LED_MODE_STEADY_ON  1U   /* 常亮（按键后） */
#define LED_MODE_STEADY_OFF 2U   /* 常灭（再按一次） */
#define LED_MODE_NUM        3U

/* 当前接了几路舵机。TIM3 四通道全部启用：PA6/PA7/PB0/PB1 */
#define SERVO_COUNT         4U

/* 演示姿态表：几组"四路互不相同"的目标角，用来证明四路是独立输出 */
#define SERVO_POSE_NUM      3U

/* ---------- T4 I2C 姿态检测参数（全部集中在此，便于答辩指认） ---------- */
#define MPU_I2C_TIMEOUT_MS     10U      /* 单次读写超时：远小于 1 s 故障窗口 */
#define MPU_READ_PERIOD_MS     20U      /* 50 Hz 采样，与舵机刷新节拍同频 */
#define MPU_CALIB_SAMPLES      250U     /* 250 x 20 ms = 5 s 静止零偏（注意事项 5-5） */
#define MPU_CALIB_APPROACH_DEG 8.0f     /* 零偏前消隙预偏：先到 90-8=82°，再从下方回到 90° */
#define MPU_CALIB_SETTLE_MS    1500U    /* 回中后机械停稳等待，之后才开始 5 s 零偏采样 */
#define MPU_TILT_SIGN          (-1.0f)  /* 实测倾角方向与指令相反，取 -1 对齐（标定 2026-11-25） */
#define MPU_RECOVER_HITS       5U       /* 连续 5 次读成功且重新配置成功才解除故障 */
#define MPU_PRINT_PERIOD_MS    500U     /* 2 Hz 打印，避免 printf 长期占用控制节拍 */
#define MPU_RESCAN_PERIOD_MS   1000U    /* 故障态每隔 1 s 清总线并重扫，支持热插恢复 */
#define MPU_STATUS_I2C_FAIL    0x10U    /* 协议 status bit4：I2C 传感器失效 */
#define MPU_STATUS_FAULT       0x04U    /* 协议 status bit2：故障态 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/**
  * @brief 舵机表的一行：只写四路之间不同的项，公共项由宏补齐
  * @note  用指定初始化器（designated initializer，C99 起支持），字段与书写顺序无关，
  *        以后往结构体里加字段也不会把已有数据错位。答辩问到"为什么这么写"可以答这个。
  */
#define SERVO_ENTRY(ch, dir_sign, trim_v, home_v, lim_min, lim_max)  \
  { .htim          = &htim3,                                         \
    .channel       = (ch),                                           \
    .dir           = (dir_sign),                                     \
    .trim_us       = (trim_v),                                       \
    .home_deg      = (home_v),                                       \
    .limit_min_deg = (lim_min),                                      \
    .limit_max_deg = (lim_max),                                      \
    .pulse_min     = SERVO_PULSE_MIN_US,                             \
    .pulse_max     = SERVO_PULSE_MAX_US,                             \
    .pulse_target  = SERVO_PULSE_MID_US,                             \
    .pulse_now     = SERVO_PULSE_MID_US }

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 舵机表：四路全部挂在 TIM3，引脚 PA6/PA7/PB0/PB1 对应 CH1~CH4。
 * 顺序即机械臂的关节顺序：Q1 底座、Q2 肩、Q3 肘、Q4 夹爪。
 * 每一行的差异项（方向 / 零位微调 / 回零角 / 软限位）就是 T3 的标定结果，
 * 标定完成后只改这张表，控制代码一行不动。 */
static Servo_t g_servos[SERVO_COUNT] =
{
  /*            通道          方向  零位µs  回零角          限位下限            限位上限 */
  SERVO_ENTRY(TIM_CHANNEL_1,  -1,     0,  SERVO_HOME_DEG, 0.0f, 180.0f),  /* Q1底座: 旋转轴无死点, 放开到满行程0~180°做标定 */
  SERVO_ENTRY(TIM_CHANNEL_2,  -1,     0,  SERVO_HOME_DEG, 0.0f, 120.0f),  /* Q2大臂: dir=-1=角度减小向下; 限位0~120°供50~120往复 */
  SERVO_ENTRY(TIM_CHANNEL_3,  +1,     0,  SERVO_HOME_DEG, SERVO_LIMIT_MIN_DEG, SERVO_LIMIT_MAX_DEG),
  SERVO_ENTRY(TIM_CHANNEL_4,  +1,     0,  SERVO_HOME_DEG, 0.0f, 115.0f),  /* Q4夹爪: 上限115°供55~115往复, 注意>90为夹紧方向勿打齿 */
};

static uint32_t g_servo_tick = 0U;   /* 上一次脉宽推进时刻 */
static uint32_t g_traj_tick  = 0U;   /* T2：上一次 200Hz 插补拍时刻 */
static Traj_Move_t g_traj_move = {0}; /* T2：当前四轴联动插补状态 */

/* ---------- T2 留痕：每插补拍记录四路脉宽，供 SWD 读出后核对判据 ----------
 * 「同起同停 / 角速度无跳变 / 200Hz / 长行程不丢步」四条判据都要求时间序列，
 * 只打印终点到达值证明不了。256 拍 @5ms = 1.28 s，够覆盖一次 1200 ms 的联动。
 * volatile：只写不读，不加会被 -Os 优化掉（与 g_rep_meas 同类处理）。 */
#define T2_LOG_N  256U
static volatile uint16_t g_t2_log[T2_LOG_N][SERVO_COUNT];
static volatile uint16_t g_t2_log_idx = 0U;   /* 已写行数；第 0 行是起点 */
/* 同拍的规划进度 s×65535（16 位满量程，分辨率 0.0015%）：
 * 四轴共用同一个 s，用来证明"起止时刻相同"不是脉宽取整后看花眼。
 * 用满量程而不是百分比，是因为第 1 拍的 s 只有 0.0017%，按百分比会被取整成 0。 */
static volatile uint16_t g_t2_log_s[T2_LOG_N];

/* T2 自测：1 = 回零后自动跑一次长行程联动（无上位机也能验证判据）。
 * 正式固件里上位机 0x20 带 duration 时走同一条插补路径，本开关只影响上电自测。
 * 2026-11-29 已用 =1 完成判据实测（见 evidence/T2_analysis.md），现改回 0：
 * 上电只回零待命，不会被一次自动联动打断演示或摇杆操作。 */
#define T2_SELFTEST_MODE  0U
#if (T2_SELFTEST_MODE != 0U)
/* 四轴行程刻意取成互不相同，但不再用 10° 这种极端小行程：
 * 小行程轴在 1µs 分辨率下前几拍看不出来，容易被误判成"不同起"。 */
static const float g_t2_selftest_tgt[SERVO_COUNT] = {150.0f, 50.0f, 60.0f, 55.0f};
#endif
static uint8_t  g_homed      = 0U;   /* 1 = 上电回零已完成，可以开始后续动作 */
static uint8_t  g_limit_hit  = 0U;   /* 1 = 本拍有目标角被软限位钳位过 */
static volatile uint8_t g_limit_latch = 0U;  /* 1 = 曾发生越界钳位（锁存，供 T3 status bit6 与 SWD 读取） */
static uint32_t g_led_tick   = 0U;   /* T0 蓝灯 1 Hz 翻转时刻 */
/* T0 按键翻 LED：状态与消抖（与标定/扫描按键状态变量分开，互不干扰） */
static uint8_t  g_led_mode    = LED_MODE_BLINK;   /* 当前 LED 显示模式 */
static volatile uint8_t  g_led_key_cnt = 0U;      /* 按键累计按下次数（SWD 可读，作留痕） */
static uint8_t  g_t0_key_state = 1U;   /* PA0 上次电平：内部上拉，平时为高 */
static uint32_t g_t0_key_tick  = 0U;   /* 消抖计时 */

#if (SERVO_CALIB_MODE != 0U)
#if (SERVO_HOLD_CENTER_MODE == 0U)
/* 单关节标定：一次只让一个关节在 ±5° 内来回摆，其余三路锁死中位。
 * 碰一下 A0→GND（PA0 下降沿）切到下一个关节：夹爪→肘→肩→底座。 */
static const uint8_t  g_calib_seq[4]   = {3U, 2U, 1U, 0U}; /* Q4夹爪→Q3肘→Q2肩→Q1底座 */
static const char    *g_calib_name[4]  = {"夹爪", "肘", "肩", "底座"};
static uint8_t  g_calib_sel   = 0U;   /* g_calib_seq 下标：0=夹爪（默认先调） */
static float    g_calib_deg   = SERVO_HOME_DEG;  /* 手动步进当前角度，碰 A0 减 5° */
static uint8_t  g_key_state   = 1U;   /* PA0 上次电平，内部上拉默认高 */
static uint32_t g_key_tick    = 0U;   /* 按键消抖计时 */
#endif
static uint32_t g_calib_tick  = 0U;   /* 应用节拍 */
#if ((SERVO_CALIB_MODE != 0U) && (SERVO_HOLD_CENTER_MODE != 0U) && (SERVO_SWEEP_MODE != 0U))
/* 往复状态：索引即关节号 Q1/Q2/Q3/Q4。SWEEP_TARGET=1 时只有 Q2 往复, 其余锁中位 */
static const float g_sweep_lo[4] = {SWEEP_Q1_LO, SWEEP_Q2_LO, SWEEP_Q3_LO, SWEEP_Q4_LO};
static const float g_sweep_hi[4] = {SWEEP_Q1_HI, SWEEP_Q2_HI, SWEEP_Q3_HI, SWEEP_Q4_HI};
static float    g_sweep_cur[4]  = {90.0f, 90.0f, 90.0f, 90.0f};
static int8_t   g_sweep_dir[4]  = {-1, -1, -1, -1};  /* -1=往下限, +1=往上限 */
static uint8_t  g_sweep_tick_div  = 0U;    /* 分频计数 */
static uint8_t  g_sweep_print_div = 0U;    /* 打印节流 */
#if (SWEEP_TARGET == 1U)
/* 重复定位精度自动采样（SWEEP_TARGET=1 时生效）：到底端停 2s 记一次倾角, 满 10 次停止 */
static volatile float g_rep_meas[10] = {0};  /* volatile: 只写不读也要保留, 供 SWD 读出 */
static volatile uint32_t g_rep_ms[10] = {0}; /* 每次采样时刻(ms)，用于判断是温漂还是跳齿 */
/* 采样瞬间 Q2 的实际/目标脉宽：用来区分"舵机收到指令但走不动(堵转)"与"指令没下发"。
 * 2026-11-29 复测发现倾角对应的转角远小于规划的 40°，必须用脉宽判断到底卡在哪。 */
static volatile uint16_t g_rep_pnow[10] = {0};
static volatile uint16_t g_rep_ptgt[10] = {0};
static uint8_t  g_rep_cnt         = 0U;    /* 已采样次数 */
static uint8_t  g_rep_warm        = 0U;    /* 预热到端次数(消除齿轮间隙, 不计入) */
static uint8_t  g_rep_dwell       = 0U;    /* 1=正在底端停留计时 */
static uint8_t  g_rep_hold        = 0U;    /* 1=采样完成, 停止往复 */
static uint32_t g_rep_tick        = 0U;    /* 停留计时 */
#define REP_WARMUP_HITS  3U                /* 预热次数: 前3次到端点不停留不采样 */
/* 底端停留时间：给倾角滤波收敛即可，不宜过长。
 * 2026-11-25 用 2000ms 时极差 1.733°，且呈"前 7 次很稳、第 8 次跳一级台阶"，
 * 怀疑是采样总时长过长引入的温漂。本次改 800ms 复测以区分温漂与齿轮跳齿。 */
#define REP_DWELL_MS     1500U

/* 重复定位测量时 Q3 小臂的锁定位（仅 SWEEP_TARGET=1 生效）。
 * 90° 时小臂水平伸出、力臂最长，Q2 舵机顶不住；收拢到 60° 显著减载。 */
#define SWEEP_LOCK_Q3_DEG  60.0f
#endif /* SWEEP_TARGET == 1U */
#endif
#if ((SERVO_HOLD_CENTER_MODE != 0U) && (SERVO_CENTER_SCAN != 0U))
/* 停止点扫描：手动切档。上电停在第 1 档不动，碰一下 A0 进下一档，5 档循环。
 * 节奏完全由用户控制，便于逐档看清是否静止。 */
static const float    g_scan_deg[5] = {82.0f, 86.0f, 90.0f, 94.0f, 98.0f};
static const uint16_t g_scan_us[5]  = {1411U, 1456U, 1500U, 1544U, 1589U};
static uint8_t  g_scan_idx    = 0U;   /* 当前档位 0..4 */
static uint8_t  g_key_state_s = 1U;   /* PA0 上次电平 */
static uint32_t g_key_tick_s  = 0U;   /* 按键消抖计时 */
#endif
#else
static uint32_t g_demo_tick  = 0U;   /* 演示换姿态时刻 */
static uint8_t  g_demo_step  = 0U;   /* 当前姿态序号 */

/**
  * 演示姿态表：每一行四个角度互不相同，用来证明四路是「各走各的」而不是同步动的。
  * 最后一行回到中位，方便下一轮重新观察。
  * 注意：这些角度会被每路的软限位再钳位一次，所以即使写超了也不会撞死点。
  */
static const float g_demo_pose[SERVO_POSE_NUM][SERVO_COUNT] =
{
  /* 四路互不相同，且全部落在保守限位 70°~110° 内，避免装臂后撞机械死点 */
  {  70.0f,  78.0f, 102.0f, 110.0f },
  { 110.0f, 102.0f,  78.0f,  70.0f },
  {  90.0f,  90.0f,  90.0f,  90.0f },
};
#endif

/* ---------- T4 运行状态 ---------- */
static MPU6050_Raw_t   g_mpu_raw;
static MPU6050_Calib_t g_mpu_calib;
static uint32_t g_mpu_tick       = 0U;
static uint32_t g_mpu_print_tick = 0U;
static uint8_t  g_mpu_fault      = 0U;    /* 1 = I2C 故障安全态 */
static uint8_t  g_mpu_recover    = 0U;    /* 恢复观察期的连续成功次数 */
static uint8_t  g_mpu_status     = 0U;    /* 对应协议 0x10 帧 status 字节 */
static float    g_mpu_tilt_deg   = 0.0f;  /* 相对零偏姿态的有符号倾角 */
static float    g_tilt_filt_deg  = 0.0f;   /* 低通滤波后的倾角（T4 用，独立于 sweep 模式） */
static uint8_t  g_tilt_filt_init = 0U;     /* 倾角滤波首拍直接赋值的标志 */
static uint8_t  g_i2c_scan_hits[128];      /* 地址扫描位图：1=该地址有 ACK，供 SWD 诊断 */
static uint8_t  g_i2c_scan_count = 0U;     /* 扫描命中的器件个数；0=物理链路没通 */
static uint8_t  g_mpu_addr7      = 0x68U;  /* 实际采用的 7 位地址 0x68 / 0x69 */
static uint32_t g_mpu_rescan_tick = 0U;    /* 故障态重扫节拍 */
static uint8_t  g_calib_prep      = 0U;    /* 零偏前置状态机: 0发预偏 1等预偏到位 2回中停稳 3采样 */
static uint32_t g_calib_prep_tick = 0U;    /* 零偏前置计时 */
static uint8_t  g_manual_hold     = 0U;    /* 1=上位机接管, Q3保持0x20指定角, 不自动sweep */
static float    g_last_target_deg[SERVO_COUNT] =
  { SERVO_HOME_DEG, SERVO_HOME_DEG, SERVO_HOME_DEG, SERVO_HOME_DEG };

/* A2 协议环回留痕：摇杆发出的帧数（g_joy_dbg_frames，见 joystick.c）应当与
 * 这里成功解析的帧数相等；不等说明有帧被帧头/长度/CRC 检查丢掉了。
 * 答辩时用 SWD 读这两个地址，数字相等即证明"摇杆真的走了这套协议"。 */
volatile uint32_t g_proto_target_cnt = 0U;

/* 故障门控留痕：传感器失效期间收到、但被安全门控拒绝执行的目标帧数。
 * 摇杆/上位机帧仍会被正常解析（g_proto_target_cnt 照常增长，零丢帧证据不受影响），
 * 只是不改写舵机目标。SWD 读本计数器即可证明"故障时指令确实被拦住"。 */
volatile uint32_t g_proto_fault_reject = 0U;

/* ---------- T3 越界钳位验证留痕（volatile: 只写不读也要保留，供 SWD 读出） ---------- */
#if (T3_CLAMP_TEST_MODE != 0U)
static uint8_t  g_t3_phase      = 0U;    /* 0=已下发超上限目标 1=已下发超下限目标 */
static uint32_t g_t3_phase_tick = 0U;    /* 相位切换计时 */
static volatile float    g_t3_deg[2]    = {0.0f, 0.0f};  /* 钳位后的目标角 */
static volatile uint16_t g_t3_pulse[2]  = {0U, 0U};      /* 钳位后的脉宽（应落在 500~2500） */
static volatile uint8_t  g_t3_status[2] = {0U, 0U};      /* 对应 status 字节（应含 bit6=0x40） */
#endif
#if (SERVO_CALIB_MODE != 0U)
/* ---------- T5a 通信运行状态 ---------- */
static uint32_t g_proto_report_tick = 0U;   /* 状态上报节拍 */
static uint32_t g_proto_last_rx     = 0U;   /* 最近收到有效下行帧时刻；0=从未收到 */
static uint8_t  g_proto_estop       = 0U;   /* 1=急停生效，拒绝一切新目标 */
static uint8_t  g_cur_joint = 0U;         /* 当前点动的关节索引 0~3 */
#else
static uint8_t  g_cur_joint = 0xFFU;      /* 演示模式四路同动，不指定单一关节 */
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void T4_BusReset(void);
static void T4_ScanBus(void);
static void T4_SelectAddr(void);
#if ((SERVO_CALIB_MODE != 0U) && (SERVO_HOLD_CENTER_MODE == 0U))
static void Calib_KeyTask(uint32_t now);
#endif
#if ((SERVO_HOLD_CENTER_MODE != 0U) && (SERVO_CENTER_SCAN != 0U))
static void Scan_KeyTask(uint32_t now);
#endif
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#if ((SERVO_CALIB_MODE != 0U) && (SERVO_HOLD_CENTER_MODE == 0U))
/**
  * @brief 单关节标定：碰一下 PA0→GND，当前关节松开 5°（手动步进）
  * @note  PA0 内部上拉，平时为高；碰 GND 变低。20 ms 消抖。
  *        90° = 夹爪闭合位，角度减小 = 张开。每碰一次 g_calib_deg 减 5°，
  *        下限 0°（约等于电气全行程），用户想松多少碰多少，随时可停。
  */
static void Calib_KeyTask(uint32_t now)
{
  uint8_t lv = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;

  if (lv != g_key_state)
  {
    if ((now - g_key_tick) >= 20U)
    {
      g_key_state = lv;
      g_key_tick  = now;
      if (lv == 0U)   /* 下降沿：碰了一下 A0 与 GND */
      {
        if (g_calib_deg > 5.0f)
        {
          g_calib_deg -= 5.0f;
          printf("[KEY] Q%u %s 松开一步 -> %d deg (0.1deg)\r\n",
                 (unsigned)(g_calib_seq[g_calib_sel] + 1U),
                 g_calib_name[g_calib_sel], (int)(g_calib_deg * 10.0f));
        }
        else
        {
          g_calib_deg = 0.0f;
          printf("[KEY] 已到下限 0 deg，不再松开\r\n");
        }
      }
    }
  }
}
#endif

#if ((SERVO_HOLD_CENTER_MODE != 0U) && (SERVO_CENTER_SCAN != 0U))
/**
  * @brief 停止点扫描：碰一下 PA0→GND（下降沿），切到下一档
  * @note  5 档脉宽循环，绝不自动切换，节奏完全由手控制。
  *        PA0 内部上拉，平时为高；碰 GND 变低。20 ms 消抖。
  */
static void Scan_KeyTask(uint32_t now)
{
  uint8_t lv = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;

  if (lv != g_key_state_s)
  {
    if ((now - g_key_tick_s) >= 20U)
    {
      g_key_state_s = lv;
      g_key_tick_s  = now;

      if (lv == 0U)   /* 下降沿：碰了一下 A0 与 GND */
      {
        g_scan_idx = (uint8_t)((g_scan_idx + 1U) % 5U);
        printf("[SCAN] 档 %u/5  Q4 target=%u us，其余三路中位\r\n",
               (unsigned)(g_scan_idx + 1U), (unsigned)g_scan_us[g_scan_idx]);
      }
    }
  }
}
#endif

/**
  * @brief T0 板级自检：按键翻转 LED（任务书 T0 判据原文"按键能翻转 LED 状态"）
  * @note  PA0 内部上拉，平时为高；按下接 GND 变低。20 ms 电平稳定消抖，
  *        只在下降沿（真正按下那一刻）响应一次，长按不会连续切换。
  *        处理方式是循环切换 闪烁 → 常亮 → 常灭 → 闪烁，每次按下都能立刻看出变化。
  * @note  与 Scan_KeyTask / Calib_KeyTask 读同一个引脚，各自独立消抖：
  *        标定/扫描模式下同一次按下既切档位、又切 LED，两者互不干扰。
  */
static void T0_KeyTask(uint32_t now)
{
  uint8_t lv = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;

  if (lv != g_t0_key_state)
  {
    if ((now - g_t0_key_tick) >= 20U)   /* 电平稳定 20 ms 才算数，滤掉抖动 */
    {
      g_t0_key_state = lv;
      g_t0_key_tick  = now;

      if (lv == 0U)   /* 下降沿：按下那一刻 */
      {
        g_led_mode = (uint8_t)((g_led_mode + 1U) % LED_MODE_NUM);
        g_led_key_cnt++;

        /* 立即生效，不必等下一个 500 ms 节拍，按键响应手感干脆 */
        if (g_led_mode == LED_MODE_BLINK)
        {
          LED_OFF();                       /* 从灭开始重新闪，不会先亮半拍 */
          printf("[T0] 按键 %u 次：LED 恢复 1 Hz 闪烁\r\n", (unsigned)g_led_key_cnt);
        }
        else if (g_led_mode == LED_MODE_STEADY_ON)
        {
          LED_ON();
          printf("[T0] 按键 %u 次：LED 常亮\r\n", (unsigned)g_led_key_cnt);
        }
        else
        {
          LED_OFF();
          printf("[T0] 按键 %u 次：LED 常灭\r\n", (unsigned)g_led_key_cnt);
        }
      }
    }
  }
}

/**
  * @brief 读取并解释本次复位原因
  * @note  F1 系列上电时 POR 与 NRST 标志常同时置位，故先判 POR，
  *        否则上电会被误报为"按键复位"。读完后由调用者清除标志。
  */
static const char *Reset_Cause_Str(void)
{
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)   != 0U) return "上电复位(POR)";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)   != 0U) return "NRST 引脚复位(复位键/下载器)";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)   != 0U) return "软件复位(SFTRST)";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)  != 0U) return "独立看门狗(IWDG)";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)  != 0U) return "窗口看门狗(WWDG)";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)  != 0U) return "低功耗复位(LPWR)";
  return "未知(标志已被清除)";
}

/**
  * @brief T0 自检信息：工程名、时钟频率、复位原因
  */
static void T0_PrintBanner(void)
{
  uint32_t sysclk = HAL_RCC_GetSysClockFreq();
  uint32_t hclk   = HAL_RCC_GetHCLKFreq();
  uint32_t pclk1  = HAL_RCC_GetPCLK1Freq();
  uint32_t pclk2  = HAL_RCC_GetPCLK2Freq();

  printf("\r\n========== T0 板级自检 ==========\r\n");
  printf("工程名   : %s\r\n", APP_NAME);
  printf("芯片     : STM32F103x8 (Cortex-M3)\r\n");
  printf("系统时钟 : %lu Hz (%lu MHz)\r\n",
         (unsigned long)sysclk, (unsigned long)(sysclk / 1000000U));
  printf("HCLK     : %lu Hz\r\n", (unsigned long)hclk);
  printf("PCLK1    : %lu Hz (APB1)\r\n", (unsigned long)pclk1);
  printf("PCLK2    : %lu Hz (APB2)\r\n", (unsigned long)pclk2);
  printf("复位原因 : %s\r\n", Reset_Cause_Str());
  printf("编译时间 : %s %s\r\n", __DATE__, __TIME__);
  printf("板载 LED : PC13，上电 1 Hz 闪烁\r\n");
  printf("按键     : PA0（上拉，短接 GND），每按一次切换 LED：闪烁→常亮→常灭\r\n");
#if (SERVO_CALIB_MODE != 0U)
  printf("运行模式 : 安全巡检 CALIB_MODE=1, 限位 %d~%d deg\r\n",
         (int)SERVO_LIMIT_MIN_DEG, (int)SERVO_LIMIT_MAX_DEG);
#else
  printf("运行模式 : 正式演示 CALIB_MODE=0\r\n");
#endif
  printf("================================\r\n");
}

/**
  * @brief 把脉宽写进比较寄存器（真正输出到引脚的动作）
  * @note  "µs 直接等于 CCR" 的原因：定时器计数频率被配成 1MHz
  *        （72MHz / (PSC+1=72) = 1MHz），1 个计数就是 1µs，
  *        所以 CCR = 1500 即输出 1500µs 高电平。这是"分辨率优于 1µs"的来源。
  */
static void Servo_ApplyPulse(Servo_t *s, uint16_t pulse_us)
{
  __HAL_TIM_SET_COMPARE(s->htim, s->channel, pulse_us);
}

/**
  * @brief 关节角 → 脉宽 线性映射（含方向、零位微调与电气行程钳位）
  * @param deg 关节角，超出 [0°, 180°] 时先被电气行程钳位
  * @retval 对应的脉宽 µs
  * @note  公式：pulse = MID + dir × (deg − 90°) × K + trim
  *        K = (pulse_max − pulse_min) / 180 = 11.11 µs/°（0~180° 对应 500~2500µs）
  *        dir 用来把"关节角增大"和"脉宽增大"的方向对齐——舵机装反、或机械连杆反向时改 ±1 即可，
  *        不必改代码；trim 吸收舵盘齿的机械错位。
  */
static uint16_t Servo_AngleToPulse(const Servo_t *s, float deg)
{
  float us_per_deg;
  float pulse;

  if (deg < SERVO_ANGLE_MIN_DEG) deg = SERVO_ANGLE_MIN_DEG;
  if (deg > SERVO_ANGLE_MAX_DEG) deg = SERVO_ANGLE_MAX_DEG;

  us_per_deg = (float)(s->pulse_max - s->pulse_min)
             / (SERVO_ANGLE_MAX_DEG - SERVO_ANGLE_MIN_DEG);

  pulse = (float)SERVO_PULSE_MID_US
        + (float)s->dir * (deg - SERVO_ANGLE_MID_DEG) * us_per_deg
        + (float)s->trim_us;

  /* 第二道闸：即使 dir/trim 把结果推到电气行程之外，也不会输出越界脉宽（T3 硬要求） */
  if (pulse < (float)s->pulse_min) pulse = (float)s->pulse_min;
  if (pulse > (float)s->pulse_max) pulse = (float)s->pulse_max;

  /* +0.5f 是四舍五入，避免浮点截断带来最多 1µs 的系统性偏差 */
  return (uint16_t)(pulse + 0.5f);
}

/**
  * @brief 设定目标脉宽：先钳位到行程范围，再只记录不输出
  * @note  真正的输出由 Servo_Task() 每 20ms 推进一次，
  *        这样大角度跳变也是"分步走过去"，不会瞬间给出阶跃指令。
  */
static void Servo_SetPulse(Servo_t *s, uint16_t pulse_us)
{
  if (pulse_us < s->pulse_min) pulse_us = s->pulse_min;
  if (pulse_us > s->pulse_max) pulse_us = s->pulse_max;

  s->pulse_target = pulse_us;
}

/**
  * @brief 设定某一路的目标关节角：软限位钳位 → 换算脉宽 → 只记目标不动输出
  * @param idx 关节序号 0~SERVO_COUNT-1（0=底座 1=肩 2=肘 3=夹爪）
  * @param deg 目标关节角，°；超出该路软限位时按限位值钳位
  * @retval 1 = 本次目标超限、已被钳位；0 = 在范围内
  * @note  这是 T3 的核心接口：任何来源（演示表 / 上位机指令 / 插补器）都必须经过它，
  *        才能保证"目标角超出限位时按限位值钳位、且不输出越界脉宽"。
  */
static uint8_t Servo_SetJointAngle(uint8_t idx, float deg)
{
  Servo_t *s;
  uint8_t  clamped = 0U;

  if (idx >= SERVO_COUNT) return 0U;
  if (g_proto_estop != 0U) return 0U;   /* T5a 急停：拒绝新目标，保持冻结姿态 */

  s = &g_servos[idx];

  if (deg < s->limit_min_deg) { deg = s->limit_min_deg; clamped = 1U; }
  if (deg > s->limit_max_deg) { deg = s->limit_max_deg; clamped = 1U; }

  g_last_target_deg[idx] = deg;   /* T4/T5a：记录钳位后的实际目标角 */
  Servo_SetPulse(s, Servo_AngleToPulse(s, deg));

  if (clamped != 0U)
  {
    g_limit_hit   = 1U;
    g_limit_latch = 1U;   /* 锁存：T3 判据"越界被钳位且状态位置位"依据此位 */
  }

  return clamped;
}

/**
  * @brief 四路是否都已到达目标脉宽
  */
static uint8_t Servo_AllSettled(void)
{
  uint8_t i;

  for (i = 0U; i < SERVO_COUNT; i++)
  {
    if (g_servos[i].pulse_now != g_servos[i].pulse_target) return 0U;
  }

  return 1U;
}

/**
  * @brief 每 SERVO_TICK_MS 调用一次：把当前脉宽向目标推进一步
  * @note  限速（SLEW）有三个作用：
  *        1) 抑制过冲——指令速度低于舵机机械最大速度，舵机始终"追得上"；
  *        2) 减少电流冲击——四路同时大角度动作时不会把电源瞬间拉垮；
  *        3) 降低塑料齿被猛拽的磨损。
  */
static void Servo_Task(void)
{
  uint8_t i;

  for (i = 0U; i < SERVO_COUNT; i++)
  {
    Servo_t *s = &g_servos[i];

    if (s->pulse_now < s->pulse_target)
    {
      uint16_t step = (uint16_t)(s->pulse_target - s->pulse_now);
      s->pulse_now += (step > SERVO_SLEW_US_PER_TICK) ? SERVO_SLEW_US_PER_TICK : step;
      Servo_ApplyPulse(s, s->pulse_now);
    }
    else if (s->pulse_now > s->pulse_target)
    {
      uint16_t step = (uint16_t)(s->pulse_now - s->pulse_target);
      s->pulse_now -= (step > SERVO_SLEW_US_PER_TICK) ? SERVO_SLEW_US_PER_TICK : step;
      Servo_ApplyPulse(s, s->pulse_now);
    }
    else
    {
      /* 已到位：不重复写寄存器，避免无意义的空转 */
    }
  }
}

/**
  * @brief 启动四路 PWM，并统一给中位脉宽
  * @note  上电顺序很重要：先让四路都输出 1.5ms 再让舵机上电，
  *        否则舵机可能以未知脉宽上电而瞬间甩到极限位置。
  */
static void Servo_InitAll(void)
{
  uint8_t i;

  for (i = 0U; i < SERVO_COUNT; i++)
  {
    HAL_TIM_PWM_Start(g_servos[i].htim, g_servos[i].channel);
    Servo_ApplyPulse(&g_servos[i], SERVO_PULSE_MID_US);
  }
}

/**
  * @brief 上电回零：四路各自走到自己的 home_deg
  * @note  T3 要求"上电自动回零"。这里只设目标，真正的移动由 Servo_Task() 限速完成，
  *        所以是缓慢走过去而不是猛甩；四路同时走，最长的那个先到位，其余并行。
  */
static void Servo_HomeAll(void)
{
  uint8_t i;

  for (i = 0U; i < SERVO_COUNT; i++)
  {
    (void)Servo_SetJointAngle(i, g_servos[i].home_deg);
  }
}


/**
  * @brief 冻结四路输出：目标脉宽改成当前脉宽，PWM 仍保持位置但不再产生新运动
  * @note  任务书 T4「停止输出」按「停止下发运动指令」实现。直接关 PWM 会让带载
  *        机械臂失去保持力而塌落，反而不符合 1.4 的调试安全要求。
  */
static void Servo_FreezeAll(void)
{
  uint8_t i;

  for (i = 0U; i < SERVO_COUNT; i++)
  {
    g_servos[i].pulse_target = g_servos[i].pulse_now;
  }
}

/**
  * @brief 进入 I2C 故障安全态：立即停输出并置位 bit4 / bit2
  * @note  读周期 20 ms、单次超时 10 ms，因此最坏 30 ms 内停输出，
  *        远优于附件二「拔 SDA 后 1 秒内停止并上报故障」。
  */
static void T4_EnterFault(const char *reason)
{
  if (g_mpu_fault == 0U)
  {
    printf("[T4] FAULT: %s -> 停止输出, status=0x14 (bit4 I2C失效 + bit2 故障)\r\n", reason);
  }
  g_mpu_fault   = 1U;
  g_mpu_recover = 0U;
  g_mpu_status |= (uint8_t)(MPU_STATUS_I2C_FAIL | MPU_STATUS_FAULT);
  Servo_FreezeAll();
}

/** 传感器重新接入并稳定后解除故障（附件二判据：重新接入可恢复） */
static void T4_Recover(void)
{
  g_mpu_fault   = 0U;
  g_mpu_recover = 0U;
  g_mpu_status &= (uint8_t)~(MPU_STATUS_I2C_FAIL | MPU_STATUS_FAULT);
  printf("[T4] RECOVER: 传感器恢复, 解除故障 status=0x%02X\r\n",
         (unsigned)g_mpu_status);
}

/** 上电探测 + 准备静止零偏校准 */
static void T4_Init(void)
{
  MPU6050_CalibReset(&g_mpu_calib);
  g_calib_prep      = 0U;   /* 零偏前置：先让肘关节真实回中位再采基准 */
  g_calib_prep_tick = 0U;

  T4_ScanBus();      /* 先扫总线：结果留 RAM，SWD 可直接读，不依赖串口 */
  T4_SelectAddr();   /* AD0 被拉高时器件地址变成 0x69，自动适配 */

  if (MPU6050_Probe(&hi2c1, MPU_I2C_TIMEOUT_MS) == HAL_OK)
  {
    printf("[T4] WHO_AM_I=0x68 OK, I2C1 400kHz (PB6=SCL / PB7=SDA)\r\n");
    printf("[T4] 先令肘关节 %u°->中位 90° 消隙停稳, 再采 %u 拍零偏(约 %u s)\r\n",
           (unsigned)(SERVO_HOME_DEG - MPU_CALIB_APPROACH_DEG),
           (unsigned)MPU_CALIB_SAMPLES,
           (unsigned)((MPU_CALIB_SAMPLES * MPU_READ_PERIOD_MS) / 1000U));
  }
  else
  {
    printf("[T4] WHO_AM_I 读失败: scan_hits=%u addr7=0x%02X; 查 VCC/GND/SCL=PB6/SDA=PB7 与模块排针\r\n",
           (unsigned)g_i2c_scan_count, (unsigned)g_mpu_addr7);
    T4_EnterFault("WHO_AM_I NAK/timeout");
  }
}

/**
  * @brief 每 20 ms 读一次六轴；任何一次 NAK / 超时 / 断线都立刻进入安全态
  * @note  校准期间只累加样本，不解算也不打印；故障态下仍持续重试以便自动恢复。
  */
/** ================= T5a 通信协议 BEGIN ================= */
/** @brief 脉宽→关节角（Servo_AngleToPulse 的逆运算） */
static float Servo_PulseToAngle(uint8_t idx)
{
  Servo_t *s = &g_servos[idx];
  float us_per_deg = (float)(s->pulse_max - s->pulse_min)
                   / (SERVO_ANGLE_MAX_DEG - SERVO_ANGLE_MIN_DEG);
  float deg = SERVO_ANGLE_MID_DEG
            + (float)((int32_t)s->pulse_now - (int32_t)SERVO_PULSE_MID_US - (int32_t)s->trim_us)
            / ((float)s->dir * us_per_deg);
  if (deg < SERVO_ANGLE_MIN_DEG) deg = SERVO_ANGLE_MIN_DEG;
  if (deg > SERVO_ANGLE_MAX_DEG) deg = SERVO_ANGLE_MAX_DEG;
  return deg;
}

/** @brief 组装 status 字节（任务书 bit 定义；T3 越界钳位为 bit6） */
static uint8_t Proto_StatusByte(uint32_t now)
{
  uint8_t status = g_mpu_status;               /* 已含 bit2 故障 / bit4 I2C 失效 */
  uint8_t i;

  if (g_proto_estop != 0U) status |= PROTO_STS_FAULT;
  if ((g_proto_last_rx != 0U) && ((now - g_proto_last_rx) > PROTO_RX_TIMEOUT_MS))
    status |= PROTO_STS_CMD_TIMEOUT;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    if (g_servos[i].pulse_now != g_servos[i].pulse_target) { status |= PROTO_STS_MOVING; break; }
  }
  if (g_homed == 0U) status |= PROTO_STS_HOMING;

#if (T3_LIMIT_BIT6_ENABLE != 0U)
  if (g_limit_latch != 0U) status |= PROTO_STS_LIMIT;   /* 仅 T3 复测固件置位 */
#else
  (void)g_limit_latch;   /* 协议规定 bit6 保留填 0，正式固件不读它 */
#endif

  /* bit0：0=手动 1=自动。g_manual_hold=0 时处于自动往复，如实上报 */
  if (g_manual_hold == 0U) status |= PROTO_STS_MANUAL;

  return status;
}

/** @brief 20Hz 状态帧上报（USB CDC），status 按任务书 bit 定义组装 */
static void T5_ReportTask(uint32_t now)
{
  /* static 缓冲：CDC_Transmit_FS 异步发送，函数返回后 buffer 不能失效 */
  static uint8_t frame[PROTO_FRAME_MAX];
  int16_t q_act[4];
  int16_t q_tgt[4];
  int16_t pitch;
  uint8_t status;
  uint16_t len;
  uint8_t i;

  if ((now - g_proto_report_tick) < PROTO_REPORT_PERIOD_MS) return;
  g_proto_report_tick = now;

  for (i = 0U; i < SERVO_COUNT; i++)
  {
    q_act[i] = (int16_t)(Servo_PulseToAngle(i) * 10.0f + 0.5f);
    q_tgt[i] = (int16_t)(g_last_target_deg[i] * 10.0f + 0.5f);
  }
  pitch = (int16_t)(g_mpu_tilt_deg * 10.0f + (g_mpu_tilt_deg >= 0.0f ? 0.5f : -0.5f));

  status = Proto_StatusByte(now);

  len = Proto_BuildStatus(frame, q_act, q_tgt, pitch, status);
  (void)CDC_Transmit_FS(frame, (uint16_t)len);   /* 忙则丢弃本拍，下一拍再发 */
}

/* ---- 下行指令回调 ---- */
/* T2 插补启动函数定义在文件后部的 USER CODE 0 区，这里先声明 */
static void T2_StartMoveFromDeg(const float deg[SERVO_COUNT], uint32_t duration_ms);

static void Proto_OnTarget(const int16_t q[4], uint16_t duration, uint8_t profile)
{
  uint8_t i;
  float   deg[SERVO_COUNT];

  g_proto_last_rx = HAL_GetTick();
  g_proto_target_cnt++;                         /* 帧头+长度+CRC 全部通过才走到这里 */
  if (g_proto_estop != 0U) return;              /* 急停中不执行 */

  /* B 方案：传感器故障门控。摇杆和上位机都走这个回调，这里挡住就等于两条路一起挡。
   * 位置刻意放在 g_proto_last_rx 之后：故障期间心跳/指令仍刷新超时计时，
   * 上位机不会因为传感器断线又收到"指令超时"误报（bit5 不亮）。
   * 只拒目标角，不停摇杆通信——传感器插回恢复后立即可控，符合"重新接入可恢复"。 */
  if (g_mpu_fault != 0U)
  {
    g_proto_fault_reject++;
    return;
  }

  g_manual_hold = 1U;                           /* 收到目标角即接管，退出自动 sweep */

  for (i = 0U; i < SERVO_COUNT; i++) { deg[i] = (float)q[i] / 10.0f; }

  /* 协议 4.3：duration=0 表示按最大速度；profile 0=阶跃 1=梯形 2=S 曲线。
   * duration>0 且 profile≠0 → 走 T2 插补：四轴共用同一时长，结构性保证同起同停。
   * duration=0 或 profile=0 → 阶跃，由 Servo_Task 按 25µs/20ms 限速推进。
   * 摇杆发的帧固定 duration=0 / profile=0，所以走阶跃那条，行为与加插补前一致。
   * 说明：V1.0 固件里 profile=2（S 曲线）暂按梯形实现，差别只在加加速度不连续，
   *       位移与速度曲线仍平滑，答辩如实说明。 */
  if ((duration > 0U) && (profile != 0U))
  {
    T2_StartMoveFromDeg(deg, (uint32_t)duration);
  }
  else
  {
    for (i = 0U; i < SERVO_COUNT; i++)
    {
      (void)Servo_SetJointAngle(i, deg[i]);     /* 经软限位钳位，安全 */
    }
  }
}

static void Proto_OnMode(uint8_t mode)
{
  g_proto_last_rx = HAL_GetTick();
  if (mode == 3U)                              /* 3 = 清除故障 */
  {
    g_proto_estop = 0U;
    g_limit_hit   = 0U;
    g_limit_latch = 0U;   /* 清故障同时清除越界告警位 */
  }
  else if (mode == 0U)                         /* 0 = 手动：保持 0x20 下发的角度 */
  {
    g_manual_hold = 1U;
  }
  else if (mode == 1U)                         /* 1 = 自动：恢复往复 sweep */
  {
    g_manual_hold = 0U;
  }
  else if (mode == 2U)                         /* 2 = 回零（协议 4.4）：四路回到中位 90° */
  {
    g_manual_hold = 1U;   /* 回零期间退出自动往复，避免 sweep 抢目标角 */
    g_homed       = 0U;   /* 重新进入回零态，状态帧 bit1 才会如实反映 */
    Servo_HomeAll();      /* 只设目标，实际移动仍由 Servo_Task 限速完成 */
    printf("[T5a] 0x21 mode=2 回零：四路正走向 %d deg\r\n", (int)SERVO_HOME_DEG);
  }
}

static void Proto_OnEstop(uint8_t stop)
{
  uint8_t i;
  g_proto_last_rx = HAL_GetTick();

  /* 协议 4.5：1=急停；0 保留。解除急停只能走 0x21=3，不允许用 0x22 的 0 帧解除，
   * 否则上位机误发一个 0 字节就能把急停放开，违反安全要求。 */
  if (stop != 1U) return;

  g_proto_estop = 1U;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    g_servos[i].pulse_target = g_servos[i].pulse_now;  /* 冻结在当前姿态 */
  }
}

static void Proto_OnHeartbeat(uint8_t seq)
{
  static uint8_t f[5];
  g_proto_last_rx = HAL_GetTick();
  f[0] = PROTO_SOF; f[1] = PROTO_MSG_HEARTBEAT; f[2] = 1U; f[3] = seq;
  f[4] = Proto_CRC8(f, 4U);
  (void)CDC_Transmit_FS(f, 5U);
}

static void Proto_OnVersion(void)
{
  static uint8_t f[6];
  g_proto_last_rx = HAL_GetTick();
  f[0] = PROTO_SOF; f[1] = PROTO_MSG_VERSION; f[2] = 2U; f[3] = 0x01U; f[4] = 0x00U;
  f[5] = Proto_CRC8(f, 5U);
  (void)CDC_Transmit_FS(f, 6U);
}

/* ================= T5a 通信协议 END ================= */

static void T4_Task(uint32_t now)
{
  /* 标定模式（SERVO_CALIB_MODE=1）下不跑 T4：MPU6050 故障时每秒扫 112 个 I²C
   * 地址、每个最多等 5ms，会拖慢主循环导致舵机推进明显卡顿。标定与 MPU 无关。 */
#if (SERVO_CALIB_MODE != 0U) && (T4_SELFTEST_MODE == 0U)
  (void)now;
  return;
#endif
  if ((now - g_mpu_tick) < MPU_READ_PERIOD_MS) return;
  g_mpu_tick = now;

  if (MPU6050_ReadRaw(&hi2c1, MPU_I2C_TIMEOUT_MS, &g_mpu_raw) != HAL_OK)
  {
    T4_EnterFault("I2C NAK/timeout/断线");

    /* 故障态每 1 s 清一次可能锁死的总线并重扫：把线接上后不用重新烧录即可恢复 */
    if ((now - g_mpu_rescan_tick) >= MPU_RESCAN_PERIOD_MS)
    {
      g_mpu_rescan_tick = now;
      T4_ScanBus();
      T4_SelectAddr();
    }
    return;
  }

  if (g_mpu_fault != 0U)
  {
    /* 恢复流程：第一次成功时重新配置寄存器（模块可能掉过电），再连续观察若干拍 */
    if (g_mpu_recover == 0U)
    {
      if (MPU6050_Probe(&hi2c1, MPU_I2C_TIMEOUT_MS) != HAL_OK) return;
    }
    g_mpu_recover++;
    if (g_mpu_recover >= MPU_RECOVER_HITS) T4_Recover();
    return;
  }

  if (g_mpu_calib.ready == 0U)
  {
    /* 零偏必须在"真实机械中位"采：上电前臂停在上次任意角度，若上电即采，
     * 基准就会记在那个姿态，导致实测角整体偏移（实测偏约 +22° 即此因）。
     * 前置动作：先把肘关节推离中位到 82° 消除齿轮间隙，再回到 90° 停稳
     * 1.5 s，让连杆与舵盘完全落位，然后才开始 250 拍零偏采样。 */
    if (g_calib_prep < 2U)
    {
      uint16_t prep_pulse = (g_calib_prep == 0U)
        ? Servo_AngleToPulse(&g_servos[2U], SERVO_HOME_DEG - MPU_CALIB_APPROACH_DEG)
        : Servo_AngleToPulse(&g_servos[2U], SERVO_HOME_DEG);

      if (g_servos[2U].pulse_target != prep_pulse)
      {
        Servo_SetPulse(&g_servos[2U], prep_pulse);
        g_calib_prep_tick = now;
      }
      else if (((now - g_calib_prep_tick) >= MPU_CALIB_SETTLE_MS) &&
               (g_servos[2U].pulse_now == prep_pulse))
      {
        if (g_calib_prep == 0U)
        {
          g_calib_prep = 1U;
        }
        else
        {
          g_calib_prep = 2U;   /* 已在中位停稳，允许采样零偏 */
          printf("[T4] 肘关节已回中位 90° 停稳, 开始零偏校准\r\n");
        }
        g_calib_prep_tick = now;
      }
      return;
    }

    if (MPU6050_CalibFeed(&g_mpu_calib, &g_mpu_raw, MPU_CALIB_SAMPLES) != 0U)
    {
      /* 不用 %f：newlib-nano 默认未开启浮点格式化，统一放大成整数打印 */
      printf("[T4] 零偏完成: bias_g=(%d,%d,%d) ref100=(%d,%d,%d)\r\n",
             (int)g_mpu_calib.bias[3], (int)g_mpu_calib.bias[4],
             (int)g_mpu_calib.bias[5],
             (int)(g_mpu_calib.ref[0] * 100.0f),
             (int)(g_mpu_calib.ref[1] * 100.0f),
             (int)(g_mpu_calib.ref[2] * 100.0f));
      printf("[T4] 开始输出: 目标角 vs 实测倾角 (单位 0.1deg, 对齐协议 0x10 帧)\r\n");
    }
    return;
  }

  {
    float tilt_raw = MPU6050_TiltDeg(&g_mpu_calib, &g_mpu_raw, MPU_TILT_SIGN);
    /* 一阶低通: 首拍直接赋值避免从0爬升, 之后每拍逼近30%滤掉抖动 */
    if (g_tilt_filt_init == 0U)
    {
      g_tilt_filt_deg = tilt_raw;
      g_tilt_filt_init = 1U;
    }
    else
    {
      g_tilt_filt_deg += MPU_TILT_LPF_ALPHA * (tilt_raw - g_tilt_filt_deg);
    }
    g_mpu_tilt_deg = g_tilt_filt_deg;
  }
}

/**
  * @brief 2 Hz 打印：至少一个俯仰关节同时显示「目标角」与「实测倾角」
  * @note  Q2 肩 / Q3 肘是俯仰关节，贴在小臂上的模块会跟着它们转；
  *        Q1 底座是竖直轴、Q4 夹爪是开合，都不改变重力方向，标记为不适用。
  *        零偏在中位 90 deg 姿态下采集，故 实测角 = 90 deg + 相对倾角，
  *        与舵机目标角同量纲，可直接相减得到误差（附件二判据 <=3 deg）。
  */
static void T4_Print(uint32_t now)
{
  int     tgt10, meas10, err10;
  int16_t gyro[3];

  if ((now - g_mpu_print_tick) < MPU_PRINT_PERIOD_MS) return;
  g_mpu_print_tick = now;

  if (g_mpu_calib.ready == 0U) return;

  MPU6050_GyroBiasRemoved(&g_mpu_calib, &g_mpu_raw, gyro);
  meas10 = (int)((SERVO_HOME_DEG + g_mpu_tilt_deg) * 10.0f + 0.5f);

  if ((g_cur_joint == 1U) || (g_cur_joint == 2U))
  {
    tgt10 = (int)(g_last_target_deg[g_cur_joint] * 10.0f + 0.5f);
    err10 = meas10 - tgt10;
    if (err10 < 0) err10 = -err10;

    printf("[T4] Q%u tgt=%d meas=%d err=%d jog=Q%u st=0x%02X ax=%d ay=%d az=%d g=%d,%d,%d\r\n",
           (unsigned)(g_cur_joint + 1U), tgt10, meas10, err10,
           (unsigned)(g_cur_joint + 1U), (unsigned)g_mpu_status,
           (int)g_mpu_raw.ax, (int)g_mpu_raw.ay, (int)g_mpu_raw.az,
           (int)gyro[0], (int)gyro[1], (int)gyro[2]);
  }
  else
  {
    printf("[T4] Q3 tgt=%d meas=%d (jog=非俯仰轴, 误差不适用) st=0x%02X ax=%d ay=%d az=%d\r\n",
           (int)(g_last_target_deg[2] * 10.0f + 0.5f), meas10,
           (unsigned)g_mpu_status,
           (int)g_mpu_raw.ax, (int)g_mpu_raw.ay, (int)g_mpu_raw.az);
  }
}


/**
  * @brief I2C 总线硬复位：解掉 F1 硬件 I2C 常见的 BUSY 锁死
  * @note  从机读到一半被拔线时会一直拉住 SDA，SR2.BUSY 恒为 1，
  *        此后 HAL_I2C_Mem_Read() 每次都直接返回 HAL_BUSY，单纯重试永远好不了。
  *        做法：PB6/PB7 临时切成开漏 GPIO，手动打 9 个 SCL 脉冲让从机吐完剩余位，
  *        再补一个 STOP，然后复位 I2C1 外设并重新初始化，恢复成 AF_OD。
  */
static void T4_BusReset(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t  i;
  volatile uint32_t d;

  HAL_I2C_DeInit(&hi2c1);

  gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode  = GPIO_MODE_OUTPUT_OD;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
  for (d = 0U; d < 60U; d++) { }

  for (i = 0U; i < 9U; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    for (d = 0U; d < 60U; d++) { }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    for (d = 0U; d < 60U; d++) { }
  }

  /* STOP：SCL 为高时 SDA 由低变高 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  for (d = 0U; d < 60U; d++) { }
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  for (d = 0U; d < 60U; d++) { }
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  for (d = 0U; d < 60U; d++) { }

  __HAL_RCC_I2C1_FORCE_RESET();
  __HAL_RCC_I2C1_RELEASE_RESET();
  MX_I2C1_Init();
}

/**
  * @brief 扫描 I2C 总线 0x08~0x77，结果留在 RAM 供 ST-LINK/SWD 直接读
  * @note  hits[0x68]=1 -> MPU6050 在默认地址；hits[0x69]=1 -> AD0 被拉高；
  *        count=0      -> 总线上没有任何器件应答，问题在物理接线/供电/接触，
  *                        与 I2C 外设配置无关（这一步能把故障范围一刀切开）。
  */
static void T4_ScanBus(void)
{
  uint8_t addr;

  T4_BusReset();

  for (addr = 0U; addr < 128U; addr++) g_i2c_scan_hits[addr] = 0U;
  g_i2c_scan_count = 0U;

  for (addr = 0x08U; addr <= 0x77U; addr++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)((uint16_t)addr << 1), 1U, 5U) == HAL_OK)
    {
      g_i2c_scan_hits[addr] = 1U;
      g_i2c_scan_count++;
      printf("[T4] SCAN hit 0x%02X\r\n", (unsigned)addr);
    }
  }
  printf("[T4] SCAN done, hits=%u\r\n", (unsigned)g_i2c_scan_count);
}

/** 按扫描结果选地址：AD0 接地 0x68，AD0 拉高 0x69；没扫到则保持原值不动 */
static void T4_SelectAddr(void)
{
  if (g_i2c_scan_hits[0x68] != 0U)      g_mpu_addr7 = 0x68U;
  else if (g_i2c_scan_hits[0x69] != 0U) g_mpu_addr7 = 0x69U;

  if (g_i2c_scan_count != 0U)
  {
    MPU6050_SetAddr((uint8_t)((uint16_t)g_mpu_addr7 << 1));
  }
}


/**
  * @brief T2：以四路目标角（°）启动一次四轴联动插补
  * @note  所有目标角先经 Servo_SetJointAngle() 做 T3 软限位钳位并换算成脉宽，
  *        再交给插补器；四轴共用同一个 duration，故同起同停。
  * @note  duration_ms 会被"速度上限保护"自动抬高：脉宽每 20ms 最多走
  *        SERVO_SLEW_US_PER_TICK(25µs)，1µs 至少要 0.8ms。上位机给的时间
  *        太短时舵机跟不上，四轴会在末端各自追赶，同起同停就名存实亡。
  *        duration=0（协议规定"按最大速度"）因此正好被抬到理论最短时间。
  */
static void T2_StartMoveFromDeg(const float deg[SERVO_COUNT], uint32_t duration_ms)
{
  uint8_t  i;
  uint16_t start_us[SERVO_COUNT];
  uint16_t target_us[SERVO_COUNT];
  uint32_t max_d_us = 0U;
  uint32_t min_ms;

  for (i = 0U; i < SERVO_COUNT; i++)
  {
    uint32_t d;

    start_us[i]  = g_servos[i].pulse_now;
    /* 先钳位+换算，取回目标脉宽；不改 pulse_now */
    (void)Servo_SetJointAngle(i, deg[i]);
    target_us[i] = g_servos[i].pulse_target;

    d = (target_us[i] > start_us[i]) ? (uint32_t)(target_us[i] - start_us[i])
                                     : (uint32_t)(start_us[i] - target_us[i]);
    if (d > max_d_us) max_d_us = d;
  }

  min_ms = (max_d_us * 20U) / SERVO_SLEW_US_PER_TICK;
  if (duration_ms < min_ms) duration_ms = min_ms;

  /* 留痕清零：第 0 行写起点，之后每拍由 T2_Task 追加一行 */
  for (i = 0U; i < SERVO_COUNT; i++) { g_t2_log[0][i] = start_us[i]; }
  g_t2_log_s[0] = 0;
  g_t2_log_idx = 1U;

  (void)Traj_Start(&g_traj_move, start_us, target_us, duration_ms);
}

/**
  * @brief T2：每 5ms 推进一拍插补，把四路当前脉宽写入输出
  * @note  插补直接算绝对值并写 pulse_now/pulse_target，不再走 Servo_Task 的限速，
  *        否则会把规划好的梯形速度二次限速、破坏"同起同停"。
  */
static void T2_Task(uint32_t now)
{
  uint16_t out[TRAJ_AXIS_COUNT];
  uint8_t  i;
  uint8_t  done;

  if ((now - g_traj_tick) < TRAJ_TICK_MS) return;
  g_traj_tick = now;

  if (Traj_IsBusy(&g_traj_move) == 0U) return;

  done = Traj_Step(&g_traj_move, out);
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    g_servos[i].pulse_target = out[i];
    g_servos[i].pulse_now    = out[i];
    Servo_ApplyPulse(&g_servos[i], out[i]);
  }

  /* 留痕：每拍追加一行（第 0 行是起点，已在 T2_StartMoveFromDeg 写过） */
  if (g_t2_log_idx < T2_LOG_N)
  {
    for (i = 0U; i < SERVO_COUNT; i++) { g_t2_log[g_t2_log_idx][i] = out[i]; }
    g_t2_log_s[g_t2_log_idx] = (uint16_t)(Traj_Progress(&g_traj_move) * 65535.0f + 0.5f);
    g_t2_log_idx++;
  }

  if (done != 0U)
  {
    printf("[T2] 插补完成: 四轴同起同停, %u 拍 @ 200Hz, 留痕 %u 行\r\n",
           (unsigned)g_traj_move.total_ticks, (unsigned)g_t2_log_idx);
  }
}

#if (T2_SELFTEST_MODE != 0U)
/**
  * @brief T2 自测：回零完成并静置 800ms 后，自动跑一次长行程四轴联动
  * @note  目的：不依赖上位机也能复现判据。四轴目标刻意取成互不相同的行程
  *        （底座 +60°、肩 −40°、肘 +10°、夹爪 −35°），只要同起同停成立，
  *        日志里四路应在同一拍开始变化、同一拍停住。
  *        g_manual_hold=1 是为了让标定模式的 sweep 让出目标角。
  */
static void T2_SelfTestTask(uint32_t now)
{
  static uint8_t  s_started = 0U;
  static uint32_t s_tick    = 0U;

  if (s_started != 0U) return;
  if (g_homed == 0U) { s_tick = 0U; return; }
  if (s_tick == 0U)  { s_tick = now; return; }
  if ((now - s_tick) < 800U) return;

  s_started     = 1U;
  g_manual_hold = 1U;                          /* 让 sweep 停手，目标角归插补独占 */
  T2_StartMoveFromDeg(g_t2_selftest_tgt, 1200U);
  printf("[T2] 自测启动: 150/50/100/55, 1200ms, 四轴联动\r\n");
}
#endif /* T2_SELFTEST_MODE */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  MX_USB_DEVICE_Init();
  {
    static const Proto_Callbacks_t proto_cb = {
      Proto_OnTarget, Proto_OnMode, Proto_OnEstop, Proto_OnHeartbeat, Proto_OnVersion
    };
    Proto_RegisterCallbacks(&proto_cb);
  }
  /* USER CODE BEGIN 2 */
  LED_OFF();                                    /* T0：从灭开始，主循环里 1 Hz 翻转 */
  Servo_InitAll();                              /* 四路 PWM 全部启动，先给中位 1.5ms */
  g_servo_tick = HAL_GetTick();
  g_led_tick   = g_servo_tick;
#if (SERVO_CALIB_MODE == 0U)
  g_demo_tick  = g_servo_tick;
#endif
  T0_PrintBanner();               /* T0：开机打印自检信息（工程名/时钟/复位原因） */
  __HAL_RCC_CLEAR_RESET_FLAGS();  /* 读完即清，保证下次复位原因不被旧标志污染 */

  /* T3：上电自动回零。只设目标，实际移动由 Servo_Task() 限速完成，避免猛甩 */
  Servo_HomeAll();
  printf("[T3] 上电回零：四路正走向 %d deg（限速 %u us/拍）\r\n",
         (int)SERVO_HOME_DEG, (unsigned)SERVO_SLEW_US_PER_TICK);
  g_mpu_tick       = g_servo_tick;
  g_mpu_print_tick = g_servo_tick;
  T4_Init();                  /* T4：探测 MPU6050 并启动 5 s 静止零偏校准 */
#if (JOYSTICK_MODE != 0U)
  Joy_Init();                 /* 双摇杆：ADC 初始化 + 关闭自动往复（档位见 joystick.h） */
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
   
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    uint32_t now = HAL_GetTick();

#if ((SERVO_HOLD_CENTER_MODE != 0U) && (SERVO_CENTER_SCAN != 0U))
    Scan_KeyTask(now);   /* 碰 A0-GND 手动切下一档（对齿/标定模式下禁用） */
#elif ((SERVO_CALIB_MODE != 0U) && (SERVO_HOLD_CENTER_MODE == 0U))
    Calib_KeyTask(now);   /* 碰 A0-GND 切换当前标定关节（对齿模式下禁用） */
#endif
    T0_KeyTask(now);     /* T0：碰 A0-GND 翻转 LED（闪烁/常亮/常灭 循环） */

    /* ---------- 0. T0 蓝灯：默认 1 Hz 闪烁（半周期 500 ms），按键可切成常亮/常灭 ---------- */
    if (g_led_mode == LED_MODE_BLINK)
    {
      if ((now - g_led_tick) >= 500U)
      {
        g_led_tick = now;
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
      }
    }

    /* ---------- 1. 每 20 ms 推进一次脉宽（限速，抑制过冲） ---------- */
    if ((now - g_servo_tick) >= SERVO_TICK_MS)
    {
      g_servo_tick = now;
      /* T2：插补进行中时由 T2_Task 直接写脉宽，跳过限速推进，避免二次限速 */
      if (Traj_IsBusy(&g_traj_move) == 0U) Servo_Task();
    }

    /* ---------- 1a. T2：200Hz 梯形插补推进 ---------- */
#if (T2_SELFTEST_MODE != 0U)
    T2_SelfTestTask(now);   /* 自测：回零静止 800ms 后自动跑一次长行程联动 */
#endif
    T2_Task(now);

    /* ---------- 1b. T4：50 Hz 读六轴 + 故障安全态；2 Hz 打印 ---------- */
    T4_Task(now);
    T4_Print(now);
    /* ---------- 1c. T5a: 20Hz 状态帧上报（USB CDC） ---------- */
    T5_ReportTask(now);

    /* ---------- 1d. 双摇杆手动示教（JOYSTICK_MODE：0=关 1=只读 2=驱动） ---------- */
#if (JOYSTICK_MODE != 0U)
    Joy_Task(now);
#endif

    /* ---------- 2. T3 回零判定：四路都到位后才允许进入后续动作 ---------- */
    if (g_homed == 0U)
    {
      if (Servo_AllSettled() != 0U)
      {
        g_homed = 1U;
#if (SERVO_CALIB_MODE != 0U)
        g_calib_tick = now;
        printf("[T3] 回零完成，单关节标定：当前 Q4 夹爪 ±5 deg；碰 A0-GND 换下一个\r\n");
#else
        g_demo_tick = now;
        printf("[T3] 回零完成，进入四路独立演示\r\n");
#endif
      }
    }
#if (SERVO_CALIB_MODE != 0U)
#if (SERVO_HOLD_CENTER_MODE != 0U)
#if (SERVO_SWEEP_MODE != 0U)
#if (T3_CLAMP_TEST_MODE != 0U)
    /* ---------- 3a-t3. T3 越界钳位验证 ----------
     * Q1 底座每 3 s 切换一次越界目标：相位0 下发 +999°（应钳到 limit_max=180°），
     * 相位1 下发 -999°（应钳到 limit_min=0°）；其余三路锁中位不动。
     * 每次钳位后的目标角 / 脉宽 / status 写入 RAM，SWD 直接读，不依赖串口。
     * 判据：目标角=限位值、脉宽在 500~2500µs、status bit6(0x40) 置位。 */
    else if ((now - g_calib_tick) >= SERVO_TICK_MS)
    {
      uint8_t i;

      g_calib_tick = now;

      if ((now - g_t3_phase_tick) >= 3000U)
      {
        g_t3_phase_tick = now;
        g_t3_phase = (uint8_t)((g_t3_phase + 1U) & 1U);
      }

      for (i = 0U; i < SERVO_COUNT; i++)
      {
        (void)Servo_SetJointAngle(i, (i == 0U)
                                     ? ((g_t3_phase == 0U) ? 999.0f : -999.0f)
                                     : SERVO_HOME_DEG);
      }

      g_t3_deg[g_t3_phase]    = g_last_target_deg[0];
      g_t3_pulse[g_t3_phase]  = g_servos[0].pulse_target;
      g_t3_status[g_t3_phase] = Proto_StatusByte(now);
      g_cur_joint = 0xFFU;
    }
#endif
    /* ---------- 3a-sweep. Q4 往复摆动：中位 ↔ 张开端，循环 ----------
     * 每 2.5 s 切换到另一端，其余三路始终锁中位。转出方向取张开(角度减小)，
     * 幅度到 5° 留余量，绝不往夹紧端(>90°)走，避免打齿。 */
    /* T4 零偏校准需静止 5 s。校准完成前不推进往复，否则基准在运动中采样会失真，导致 pitch 不跟随。
     * T4_SELFTEST_MODE=0（T4 不运行）时不加此约束，保持原行为。 */
    else if (((now - g_calib_tick) >= SERVO_TICK_MS) && (g_manual_hold == 0U) && ((T4_SELFTEST_MODE == 0U) || (g_mpu_calib.ready != 0U)))
    {
      uint8_t i;

      g_calib_tick = now;

      /* 往复：SWEEP_TARGET=1 仅 Q2 大臂(80↔100,方向标定); =0 三路 Q1/Q3/Q4。
       * 每步 DEG_PER_TICK 度、按 TICK_DIV 分频推进，到各自端点自动反向，非活动关节锁中位。 */
#if (SWEEP_TARGET == 1U)
      const uint8_t active = 1U;   /* Q2 大臂 */
#endif
#if ((SWEEP_TARGET == 1U) && (SWEEP_Q2_SINGLE_EN != 0))
      /* 单程定位模式：Q2 直接走到 SWEEP_Q2_SINGLE_DEG10/10 后静止, 其余三路锁中位。 */
      for (i = 0U; i < SERVO_COUNT; i++)
      {
        (void)Servo_SetJointAngle(i, (i == active)
                                     ? ((float)SWEEP_Q2_SINGLE_DEG10 / 10.0f)
                                     : SERVO_HOME_DEG);
      }
      g_cur_joint = 0xFFU;
#else
      if (++g_sweep_tick_div >= SERVO_SWEEP_TICK_DIV)
      {
        g_sweep_tick_div = 0U;
#if (SWEEP_TARGET == 1U)
        /* Q2 重复定位精度自动采样：每回到 50° 底端停 2s 记一次倾角，满 10 次停止往复。 */
        if (g_rep_hold != 0U)
        {
          /* 采样已完成：保持当前角度，不再推进 */
        }
        else if (g_rep_dwell != 0U)
        {
          if ((now - g_rep_tick) >= REP_DWELL_MS)   /* 停稳 0.8s，倾角滤波已收敛 */
          {
            if (g_rep_cnt < 10U)
            {
              g_rep_meas[g_rep_cnt] = g_mpu_tilt_deg;
              g_rep_ms[g_rep_cnt]   = now;   /* 记时刻，便于区分温漂与跳齿 */
              g_rep_pnow[g_rep_cnt] = g_servos[1U].pulse_now;     /* Q2 实际脉宽 */
              g_rep_ptgt[g_rep_cnt] = g_servos[1U].pulse_target;  /* Q2 目标脉宽 */
              g_rep_cnt++;
            }
            g_rep_dwell = 0U;
            if (g_rep_cnt >= 10U) g_rep_hold = 1U;
          }
        }
        else
        {
          g_sweep_cur[1] += (float)g_sweep_dir[1] * SERVO_SWEEP_DEG_PER_TICK;
          if (g_sweep_cur[1] <= g_sweep_lo[1])
          {
            g_sweep_cur[1] = g_sweep_lo[1];
            g_sweep_dir[1] = +1;      /* 到 50° 底端：准备向上 */
            if (g_rep_warm < REP_WARMUP_HITS)
            {
              g_rep_warm++;           /* 预热: 前几次消除齿轮间隙, 不停留不采样 */
            }
            else
            {
              g_rep_dwell = 1U;       /* 开始底端停留计时 */
              g_rep_tick  = now;
            }
          }
          else if (g_sweep_cur[1] >= g_sweep_hi[1])
          {
            g_sweep_cur[1] = g_sweep_hi[1];
            g_sweep_dir[1] = -1;
          }
        }
#else
        for (i = 0U; i < SERVO_COUNT; i++)
        {
#if (SWEEP_TARGET == 0U)
          if (i == 1U) continue;       /* 三路模式: Q2 锁中位 */
#endif
          g_sweep_cur[i] += (float)g_sweep_dir[i] * SERVO_SWEEP_DEG_PER_TICK;
          if (g_sweep_cur[i] <= g_sweep_lo[i])
          {
            g_sweep_cur[i] = g_sweep_lo[i];
            g_sweep_dir[i] = +1;
          }
          else if (g_sweep_cur[i] >= g_sweep_hi[i])
          {
            g_sweep_cur[i] = g_sweep_hi[i];
            g_sweep_dir[i] = -1;
          }
        }
#endif
      }

      for (i = 0U; i < SERVO_COUNT; i++)
      {
#if (SWEEP_TARGET == 1U)
        /* 非活动关节锁位：Q3 特意收拢到 60°，缩短力臂、给 Q2 减载。
         * 锁 90° 时小臂水平伸出，Q2 被大扭矩压得走不到位
         * （2026-11-29 实测：脉宽显示已到 1722µs，实际只走到约 85°，差 14°）。 */
        (void)Servo_SetJointAngle(i, (i == active) ? g_sweep_cur[i]
                                  : ((i == 2U) ? SWEEP_LOCK_Q3_DEG : SERVO_HOME_DEG));
#elif (SWEEP_TARGET == 0U)
        (void)Servo_SetJointAngle(i, (i == 1U) ? SERVO_HOME_DEG : g_sweep_cur[i]);
#else
        (void)Servo_SetJointAngle(i, g_sweep_cur[i]);   /* 四路全动 */
#endif
      }

      g_cur_joint = 0xFFU;
      if ((g_sweep_print_div++ % 50U) == 0U)
      {
        printf("[SWEEP] Q1=%d Q2=%d Q3=%d Q4=%d (0.1deg)\r\n",
               (int)(g_sweep_cur[0] * 10.0f), (int)(g_sweep_cur[1] * 10.0f),
               (int)(g_sweep_cur[2] * 10.0f), (int)(g_sweep_cur[3] * 10.0f));
      }
#endif
    }
#elif (SERVO_CENTER_SCAN != 0U)
    /* ---------- 3a-scan. 中位停止点扫描：手动切档，绝不自动跳 ----------
     * 只有 Q4 在当前档位的脉宽上保持，其余三路中位不动。
     * 碰一下 A0→GND 才换下一档，用户可无限观察任意一档。 */
    else if ((now - g_calib_tick) >= SERVO_TICK_MS)
    {
      uint8_t i;

      g_calib_tick = now;

      for (i = 0U; i < SERVO_COUNT; i++)
      {
        (void)Servo_SetJointAngle(i, (i == 3U) ? g_scan_deg[g_scan_idx] : SERVO_HOME_DEG);
      }

      g_cur_joint = 3U;   /* Q4 = 索引 3 */
    }
#else
    /* ---------- 3a-hold. 装配对齿模式：四路静态锁死在中立位 1500µs ----------
     * 舵机通电保持标准中位、绝对静止，便于拆下摇臂/齿轮重新调整啮合关系。
     * 不响应 A0 按键、不做任何步进，输出恒定不跳变，齿轮不会被打。 */
    else if ((now - g_calib_tick) >= SERVO_TICK_MS)
    {
      uint8_t i;

      g_calib_tick = now;

      for (i = 0U; i < SERVO_COUNT; i++)
      {
        (void)Servo_SetJointAngle(i, SERVO_HOME_DEG);
      }

      g_cur_joint = 0xFFU;    /* 无选中关节，T4 对比对象置空 */
    }
#endif
#else
    /* ---------- 3a. 单关节标定：手动步进，只有碰 A0 才动 ----------
     * 90°(1500µs) = 夹爪闭合位，角度减小 = 张开。每碰一次 A0 松开 5°，
     * 用户自己控制松到哪个位置合适，不自动扫描、不会打齿。 */
    else if ((((g_mpu_fault == 0U) || (T2_SENSOR_FREE_DEMO != 0U))) &&
             ((now - g_calib_tick) >= SERVO_TICK_MS))
    {
      uint8_t i;
      uint8_t idx = g_calib_seq[g_calib_sel];

      g_calib_tick = now;

      for (i = 0U; i < SERVO_COUNT; i++)
      {
        (void)Servo_SetJointAngle(i, (i == idx) ? g_calib_deg : SERVO_HOME_DEG);
      }

      g_cur_joint = idx;      /* T4：本拍点动的关节 */

      if (g_limit_hit != 0U)
      {
        printf("[CAL] 警告：目标角被软限位钳位\r\n");
        g_limit_hit = 0U;
      }
    }
#endif
#else
    /* ---------- 3b. 四路独立演示：每一拍给四个互不相同的目标角 ---------- */
    else if ((((g_mpu_fault == 0U) || (T2_SENSOR_FREE_DEMO != 0U))) &&
             (Traj_IsBusy(&g_traj_move) == 0U) &&
             ((now - g_demo_tick) >= SERVO_DEMO_STEP_MS))
    {
      g_demo_tick = now;
      g_demo_step = (uint8_t)((g_demo_step + 1U) % SERVO_POSE_NUM);

      /* T2：一次启动四轴联动插补，而不是直接跳到目标角 */
      T2_StartMoveFromDeg(g_demo_pose[g_demo_step], TRAJ_DEMO_DURATION_MS);

      /* 按协议习惯用 0.1° 为单位打印，450 即 45.0° */
      printf("[T1] pose %u  Q1=%d Q2=%d Q3=%d Q4=%d (0.1deg)\r\n",
             (unsigned)g_demo_step,
             (int)(g_demo_pose[g_demo_step][0] * 10.0f),
             (int)(g_demo_pose[g_demo_step][1] * 10.0f),
             (int)(g_demo_pose[g_demo_step][2] * 10.0f),
             (int)(g_demo_pose[g_demo_step][3] * 10.0f));

      if (g_limit_hit != 0U)
      {
        printf("[T3] 警告：有目标角超软限位，已按限位值钳位\r\n");
        g_limit_hit = 0U;
      }
    }
#endif

  /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* ===================== 摇杆模块的包装接口 ===================== */
/* 目的：joystick.c 不直接碰 main.c 的 static 变量/函数，只经这些接口，
 *       以后 CubeMX 重新生成 main.c 也不会破坏摇杆模块。 */

void App_SetJointAngle(uint8_t idx, float deg)
{
  (void)Servo_SetJointAngle(idx, deg);   /* 内部自带软限位 + 脉宽双重钳位 + 急停拒绝 */
}

float App_GetJointAngle(uint8_t idx)
{
  return Servo_PulseToAngle(idx);        /* 由当前脉宽反算实际关节角，用于静止时同步 */
}

void App_GetLimit(uint8_t idx, float *lo, float *hi)
{
  if ((lo == 0) || (hi == 0) || (idx >= SERVO_COUNT)) return;

  *lo = g_servos[idx].limit_min_deg;
  *hi = g_servos[idx].limit_max_deg;
}

void App_HomeCenter(void)
{
  uint8_t i;

  for (i = 0U; i < SERVO_COUNT; i++)
  {
    (void)Servo_SetJointAngle(i, SERVO_HOME_DEG);
  }

  g_manual_hold = 1U;   /* 回中后阻止 sweep 立刻把四路拉回往复轨迹 */
}

void App_ToggleEstop(void)
{
  g_proto_estop = (g_proto_estop != 0U) ? 0U : 1U;
}

uint8_t App_IsEstop(void)
{
  return g_proto_estop;
}

void App_SetManualHold(uint8_t on)
{
  g_manual_hold = (on != 0U) ? 1U : 0U;
}

/**
  * @brief printf 的最底层输出：逐字节写 USART1
  * @note  syscalls.c 中的 _write() 会调用本函数（原声明为 weak），
  *        因此这里实现即可让 printf 走串口，无需改动生成文件。
  *        __io_putchar 与 _write 的签名必须与 syscalls.c 一致。
  */
int __io_putchar(int ch)
{
  uint8_t byte = (uint8_t)ch;
  (void)HAL_UART_Transmit(&huart1, &byte, 1U, UART_TX_TIMEOUT_MS);
  return ch;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
