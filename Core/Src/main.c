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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>   /* T0 自检信息打印用；底层经 syscalls.c 的 _write 转到 __io_putchar */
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

#define SERVO_HOME_DEG         90.0f    /* 上电回零目标角（关节角，°） */

#if (SERVO_CALIB_MODE != 0U)
  /* 巡检模式：限位收窄到中位 ±15°，即使误发指令也只有小幅动作 */
  #define SERVO_LIMIT_MIN_DEG  75.0f
  #define SERVO_LIMIT_MAX_DEG  105.0f
  #define SERVO_CALIB_LOW_DEG  80.0f   /* 单路点动下端点（中位 -10°） */
  #define SERVO_CALIB_HIGH_DEG 100.0f  /* 单路点动上端点（中位 +10°） */
  #define SERVO_CALIB_STEP_MS  800U    /* 每步停留；4 路 x 2 步 = 6.4 s 一轮 */
#else
  /* 正式模式的 45°~135° 是裸舵机阶段占位值，装臂后必须逐路标定改写 */
  #define SERVO_LIMIT_MIN_DEG  45.0f
  #define SERVO_LIMIT_MAX_DEG  135.0f
#endif

/* 板载蓝灯（PC13，灌电流接法，低电平点亮）：T1 阶段只熄灭，不再参与逻辑 */
#define LED_PORT            GPIOC
#define LED_PIN             GPIO_PIN_13
#define LED_OFF()           HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET)

/* 当前接了几路舵机。TIM3 四通道全部启用：PA6/PA7/PB0/PB1 */
#define SERVO_COUNT         4U

/* 演示姿态表：几组"四路互不相同"的目标角，用来证明四路是独立输出 */
#define SERVO_POSE_NUM      3U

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
  SERVO_ENTRY(TIM_CHANNEL_1,  +1,     0,  SERVO_HOME_DEG, SERVO_LIMIT_MIN_DEG, SERVO_LIMIT_MAX_DEG),
  SERVO_ENTRY(TIM_CHANNEL_2,  +1,     0,  SERVO_HOME_DEG, SERVO_LIMIT_MIN_DEG, SERVO_LIMIT_MAX_DEG),
  SERVO_ENTRY(TIM_CHANNEL_3,  +1,     0,  SERVO_HOME_DEG, SERVO_LIMIT_MIN_DEG, SERVO_LIMIT_MAX_DEG),
  SERVO_ENTRY(TIM_CHANNEL_4,  +1,     0,  SERVO_HOME_DEG, SERVO_LIMIT_MIN_DEG, SERVO_LIMIT_MAX_DEG),
};

static uint32_t g_servo_tick = 0U;   /* 上一次脉宽推进时刻 */
static uint8_t  g_homed      = 0U;   /* 1 = 上电回零已完成，可以开始后续动作 */
static uint8_t  g_limit_hit  = 0U;   /* 1 = 本拍有目标角被软限位钳位过 */
static uint32_t g_led_tick   = 0U;   /* T0 蓝灯 1 Hz 翻转时刻 */

#if (SERVO_CALIB_MODE != 0U)
/* 安全巡检：每步只让一路在 ±10° 内点动，其余强制保持中位。
 * g_calib_step 取 0~7：step/2 决定动哪一路，step%2 决定摆向低端还是高端。
 * 每拍只给一路非中位目标；换到下一路时上一路同时回中，两者幅度均 ≤10°，
 * 因此不会出现四路同时大动作或电流峰值，也便于辨认肩/肘。 */
static uint8_t  g_calib_step = 0U;
static uint32_t g_calib_tick = 0U;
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
  { 45.0f,  60.0f, 120.0f, 135.0f },
  { 135.0f, 120.0f,  60.0f,  45.0f },
  { 90.0f,  90.0f,  90.0f,  90.0f },
};
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  s = &g_servos[idx];

  if (deg < s->limit_min_deg) { deg = s->limit_min_deg; clamped = 1U; }
  if (deg > s->limit_max_deg) { deg = s->limit_max_deg; clamped = 1U; }

  Servo_SetPulse(s, Servo_AngleToPulse(s, deg));

  if (clamped != 0U) g_limit_hit = 1U;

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
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
   
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    uint32_t now = HAL_GetTick();

    /* ---------- 0. T0 蓝灯 1 Hz 闪烁（半周期 500 ms，灌电流接法直接翻转） ---------- */
    if ((now - g_led_tick) >= 500U)
    {
      g_led_tick = now;
      HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
    }

    /* ---------- 1. 每 20 ms 推进一次脉宽（限速，抑制过冲） ---------- */
    if ((now - g_servo_tick) >= SERVO_TICK_MS)
    {
      g_servo_tick = now;
      Servo_Task();
    }

    /* ---------- 2. T3 回零判定：四路都到位后才允许进入后续动作 ---------- */
    if (g_homed == 0U)
    {
      if (Servo_AllSettled() != 0U)
      {
        g_homed = 1U;
#if (SERVO_CALIB_MODE != 0U)
        g_calib_tick = now;
        printf("[T3] 回零完成，进入安全巡检（单路 ±10 deg 点动）\r\n");
#else
        g_demo_tick = now;
        printf("[T3] 回零完成，进入四路独立演示\r\n");
#endif
      }
    }
#if (SERVO_CALIB_MODE != 0U)
    /* ---------- 3a. 安全巡检：每拍只给一路非中位目标 ---------- */
    else if ((now - g_calib_tick) >= SERVO_CALIB_STEP_MS)
    {
      uint8_t i;
      uint8_t idx = (uint8_t)(g_calib_step / 2U);
      float   deg = ((g_calib_step % 2U) == 0U)
                    ? SERVO_CALIB_LOW_DEG : SERVO_CALIB_HIGH_DEG;

      g_calib_tick = now;
      g_calib_step = (uint8_t)((g_calib_step + 1U) % (SERVO_COUNT * 2U));

      for (i = 0U; i < SERVO_COUNT; i++)
      {
        (void)Servo_SetJointAngle(i, (i == idx) ? deg : SERVO_HOME_DEG);
      }

      printf("[CAL] Q%u -> %d deg (0.1deg), 其余三路保持中位\r\n",
             (unsigned)(idx + 1U), (int)(deg * 10.0f));

      if (g_limit_hit != 0U)
      {
        printf("[CAL] 警告：目标角被软限位钳位\r\n");
        g_limit_hit = 0U;
      }
    }
#else
    /* ---------- 3b. 四路独立演示：每一拍给四个互不相同的目标角 ---------- */
    else if ((now - g_demo_tick) >= SERVO_DEMO_STEP_MS)
    {
      uint8_t i;

      g_demo_tick = now;
      g_demo_step = (uint8_t)((g_demo_step + 1U) % SERVO_POSE_NUM);

      for (i = 0U; i < SERVO_COUNT; i++)
      {
        (void)Servo_SetJointAngle(i, g_demo_pose[g_demo_step][i]);
      }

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
}

/* USER CODE BEGIN 4 */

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
