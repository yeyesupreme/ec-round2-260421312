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
#include "usbd_cdc_if.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "joystick.h"
#include "mpu6050.h"
#include "trajectory.h"
#include "protocol.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 一路舵机的全部信息：接哪个定时器、朝哪转、能转到哪、现在在哪 */
typedef struct
{
  TIM_HandleTypeDef *htim;           /* 所属定时器 */
  uint32_t           channel;        /* 通道号 */
  int8_t             dir;            /* 方向：+1 或 -1，装反了就改这个 */
  int16_t            trim_us;        /* 零位微调，补偿舵盘对不齐 */
  float              home_deg;       /* 上电回到的角度 */
  float              limit_min_deg;  /* 软件允许的最小角度 */
  float              limit_max_deg;  /* 软件允许的最大角度 */
  uint16_t           pulse_min;      /* 电气最小脉宽 */
  uint16_t           pulse_max;      /* 电气最大脉宽 */
  uint16_t           pulse_target;   /* 想去的目标脉宽 */
  uint16_t           pulse_now;      /* 当前输出的脉宽 */
} Servo_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 通信 */
#define PROTO_REPORT_PERIOD_MS  50U
#define PROTO_RX_TIMEOUT_MS     3000U
#define APP_NAME                "ec-round2-260421312"
#define UART_TX_TIMEOUT_MS      10U

/* 舵机 */
#define SERVO_PWM_FREQ_HZ       50U      /* 50Hz，周期 20ms */
#define SERVO_PULSE_MIN_US      500U     /* 最左 */
#define SERVO_PULSE_MAX_US      2500U    /* 最右 */
#define SERVO_PULSE_MID_US      1500U    /* 中间 */
#define SERVO_TICK_MS           20U      /* 每 20ms 推进一次 */
#define SERVO_SLEW_US_PER_TICK  25U      /* 每次最多改 25µs，防止过冲 */
#define SERVO_ANGLE_MIN_DEG     0.0f
#define SERVO_ANGLE_MAX_DEG     180.0f
#define SERVO_ANGLE_MID_DEG     90.0f
#define SERVO_HOME_DEG          90.0f
#define SERVO_COUNT             4U

/* 四路往复的范围：到端点自动往回走 */
#define SWEEP_Q1_LO  20.0f
#define SWEEP_Q1_HI 150.0f
#define SWEEP_Q2_LO  70.0f
#define SWEEP_Q2_HI 110.0f
#define SWEEP_Q3_LO  60.0f
#define SWEEP_Q3_HI 100.0f
#define SWEEP_Q4_LO  55.0f
#define SWEEP_Q4_HI 115.0f
#define SERVO_SWEEP_DEG_PER_TICK 2.00f   /* 每次走 2° */
#define SERVO_SWEEP_TICK_DIV     2U      /* 每 2 拍走一次，即每 40ms 一步 */

/* 板载蓝灯：接在 PC13，低电平点亮 */
#define LED_PORT            GPIOC
#define LED_PIN             GPIO_PIN_13
#define LED_ON()            HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET)
#define LED_OFF()           HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET)
#define LED_MODE_BLINK      0U
#define LED_MODE_STEADY_ON  1U
#define LED_MODE_STEADY_OFF 2U
#define LED_MODE_NUM        3U

/* 传感器 */
#define MPU_I2C_TIMEOUT_MS     10U
#define MPU_READ_PERIOD_MS     20U
#define MPU_CALIB_SAMPLES      250U     /* 采样 250 次取平均，约 5 秒 */
#define MPU_CALIB_APPROACH_DEG 8.0f     /* 先把小臂偏到 82° 消齿轮间隙 */
#define MPU_CALIB_SETTLE_MS    1500U    /* 回到中位后停 1.5 秒再采 */
#define MPU_TILT_LPF_ALPHA     0.30f    /* 倾角滤波：滤掉抖动 */
#define MPU_TILT_SIGN          (-1.0f)  /* 传感器装的方向反了，取负号对齐 */
#define MPU_RECOVER_HITS       5U       /* 连续读成功 5 次才算恢复 */
#define MPU_PRINT_PERIOD_MS    500U
#define MPU_RESCAN_PERIOD_MS   1000U
#define MPU_STATUS_I2C_FAIL    0x10U    /* 状态位：传感器失效 */
#define MPU_STATUS_FAULT       0x04U    /* 状态位：故障 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* 生成舵机表的一行：只写四路不同的地方，相同的部分这里补齐 */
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
/* 四路舵机：接 TIM3 的 CH1~CH4，对应底座/大臂/小臂/夹爪 */
static Servo_t g_servos[SERVO_COUNT] =
{
  SERVO_ENTRY(TIM_CHANNEL_1,  -1,  0,  SERVO_HOME_DEG,  0.0f, 180.0f),  /* Q1 底座 */
  SERVO_ENTRY(TIM_CHANNEL_2,  -1,  0,  SERVO_HOME_DEG,  0.0f, 120.0f),  /* Q2 大臂 */
  SERVO_ENTRY(TIM_CHANNEL_3,  +1,  0,  SERVO_HOME_DEG,  0.0f, 100.0f),  /* Q3 小臂 */
  SERVO_ENTRY(TIM_CHANNEL_4,  +1,  0,  SERVO_HOME_DEG,  0.0f, 115.0f),  /* Q4 夹爪 */
};

static uint32_t g_servo_tick = 0U;      /* 上次推进舵机的时间 */
static uint32_t g_traj_tick  = 0U;      /* 上次插补的时间 */
static Traj_Move_t g_traj_move = {0};   /* 当前插补状态 */

static uint8_t  g_homed       = 0U;     /* 1 = 上电回零完成 */
static uint32_t g_led_tick    = 0U;     /* 上次翻转灯的时间 */
static uint8_t  g_led_mode    = LED_MODE_BLINK;
static uint8_t  g_t0_key_state = 1U;    /* 按键上次电平，平时为高 */
static uint32_t g_t0_key_tick  = 0U;    /* 消抖计时 */

/* 往复状态：下标就是关节号 */
static const float g_sweep_lo[4] = {SWEEP_Q1_LO, SWEEP_Q2_LO, SWEEP_Q3_LO, SWEEP_Q4_LO};
static const float g_sweep_hi[4] = {SWEEP_Q1_HI, SWEEP_Q2_HI, SWEEP_Q3_HI, SWEEP_Q4_HI};
static float    g_sweep_cur[4]   = {90.0f, 90.0f, 90.0f, 90.0f};
static int8_t   g_sweep_dir[4]   = {-1, -1, -1, -1};
static uint8_t  g_sweep_tick_div = 0U;
static uint8_t  g_sweep_print_div = 0U;
static uint32_t g_calib_tick     = 0U;  /* 往复节拍 */

/* 传感器状态 */
static MPU6050_Raw_t   g_mpu_raw;
static MPU6050_Calib_t g_mpu_calib;
static uint32_t g_mpu_tick        = 0U;
static uint32_t g_mpu_print_tick  = 0U;
static uint32_t g_mpu_rescan_tick = 0U;
static uint8_t  g_mpu_fault       = 0U;
static uint8_t  g_mpu_recover     = 0U;
static uint8_t  g_mpu_status      = 0U;
static uint8_t  g_mpu_addr7       = 0x68U;
static float    g_mpu_tilt_deg    = 0.0f;
static float    g_tilt_filt_deg   = 0.0f;
static uint8_t  g_tilt_filt_init  = 0U;
static uint8_t  g_calib_prep      = 0U;
static uint32_t g_calib_prep_tick = 0U;

/* 通信状态 */
static uint32_t g_proto_report_tick = 0U;
static uint32_t g_proto_last_rx     = 0U;
static uint8_t  g_proto_estop       = 0U;
static uint8_t  g_manual_hold       = 0U;
static float    g_last_target_deg[SERVO_COUNT] =
  { SERVO_HOME_DEG, SERVO_HOME_DEG, SERVO_HOME_DEG, SERVO_HOME_DEG };
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void T4_BusReset(void);
static void T4_ScanBus(void);
static void T4_SelectAddr(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* 按键翻灯：碰一下 PA0 接 GND，灯在闪烁、常亮、常灭之间切换 */
static void T0_KeyTask(uint32_t now)
{
  uint8_t lv = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;

  if (lv != g_t0_key_state)
  {
    if ((now - g_t0_key_tick) >= 20U)   /* 等 20ms 确认，滤掉手抖 */
    {
      g_t0_key_state = lv;
      g_t0_key_tick  = now;

      if (lv == 0U)   /* 只在按下的那一刻算一次 */
      {
        g_led_mode = (uint8_t)((g_led_mode + 1U) % LED_MODE_NUM);

        if (g_led_mode == LED_MODE_BLINK)      { LED_OFF(); printf("[LED] 闪烁\r\n"); }
        else if (g_led_mode == LED_MODE_STEADY_ON) { LED_ON();  printf("[LED] 常亮\r\n"); }
        else                                   { LED_OFF(); printf("[LED] 常灭\r\n"); }
      }
    }
  }
}

/* 开机时打印这次复位是怎么回事 */
static const char *Reset_Cause_Str(void)
{
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)   != 0U) return "上电复位";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)   != 0U) return "复位键/下载器";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)   != 0U) return "软件复位";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)  != 0U) return "独立看门狗";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)  != 0U) return "窗口看门狗";
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)  != 0U) return "低功耗复位";
  return "未知";
}

/* 开机自检信息 */
static void T0_PrintBanner(void)
{
  uint32_t sysclk = HAL_RCC_GetSysClockFreq();

  printf("\r\n========== 板级自检 ==========\r\n");
  printf("工程名   : %s\r\n", APP_NAME);
  printf("系统时钟 : %lu MHz\r\n", (unsigned long)(sysclk / 1000000U));
  printf("复位原因 : %s\r\n", Reset_Cause_Str());
  printf("编译时间 : %s %s\r\n", __DATE__, __TIME__);
  printf("按键     : PA0 碰 GND，切换 LED：闪烁→常亮→常灭\r\n");
  printf("=============================\r\n");
}

/* 把脉宽写进定时器，引脚就输出这个宽度的脉冲 */
static void Servo_ApplyPulse(Servo_t *s, uint16_t pulse_us)
{
  __HAL_TIM_SET_COMPARE(s->htim, s->channel, pulse_us);
}

/* 角度换成脉宽：中位 90° 对应 1500µs，每度约 11.11µs */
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

  if (pulse < (float)s->pulse_min) pulse = (float)s->pulse_min;
  if (pulse > (float)s->pulse_max) pulse = (float)s->pulse_max;

  return (uint16_t)(pulse + 0.5f);   /* 四舍五入 */
}

/* 只设目标脉宽，不马上输出；真正输出交给 Servo_Task */
static void Servo_SetPulse(Servo_t *s, uint16_t pulse_us)
{
  if (pulse_us < s->pulse_min) pulse_us = s->pulse_min;
  if (pulse_us > s->pulse_max) pulse_us = s->pulse_max;
  s->pulse_target = pulse_us;
}

/* 设某一路的目标角度。所有来源都要经过这里，先按软限位钳位再换算 */
static uint8_t Servo_SetJointAngle(uint8_t idx, float deg)
{
  Servo_t *s;
  uint8_t clamped = 0U;

  if (idx >= SERVO_COUNT) return 0U;
  if (g_proto_estop != 0U) return 0U;   /* 急停时不接受新目标 */

  s = &g_servos[idx];

  if (deg < s->limit_min_deg) { deg = s->limit_min_deg; clamped = 1U; }
  if (deg > s->limit_max_deg) { deg = s->limit_max_deg; clamped = 1U; }

  g_last_target_deg[idx] = deg;
  Servo_SetPulse(s, Servo_AngleToPulse(s, deg));
  return clamped;
}

/* 四路是不是都到位了 */
static uint8_t Servo_AllSettled(void)
{
  uint8_t i;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    if (g_servos[i].pulse_now != g_servos[i].pulse_target) return 0U;
  }
  return 1U;
}

/* 每 20ms 把当前脉宽朝目标挪一点，一次最多 25µs */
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
  }
}

/* 上电先给四路中位脉宽，再让舵机通电，防止乱甩 */
static void Servo_InitAll(void)
{
  uint8_t i;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    HAL_TIM_PWM_Start(g_servos[i].htim, g_servos[i].channel);
    Servo_ApplyPulse(&g_servos[i], SERVO_PULSE_MID_US);
  }
}

/* 上电回零：四路都走各自的中位角 */
static void Servo_HomeAll(void)
{
  uint8_t i;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    (void)Servo_SetJointAngle(i, g_servos[i].home_deg);
  }
}

/* 停在原地：把目标改成当前值。不关 PWM，保持力还在 */
static void Servo_FreezeAll(void)
{
  uint8_t i;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    g_servos[i].pulse_target = g_servos[i].pulse_now;
  }
}

/* 脉宽换回角度，给状态上报用 */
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

/* 传感器断线：马上停住，点亮故障位 */
static void T4_EnterFault(void)
{
  if (g_mpu_fault == 0U) printf("[传感器] 断线，已停止\r\n");
  g_mpu_fault   = 1U;
  g_mpu_recover = 0U;
  g_mpu_status |= (uint8_t)(MPU_STATUS_I2C_FAIL | MPU_STATUS_FAULT);
  Servo_FreezeAll();
}

/* 传感器插回来并稳定后解除故障 */
static void T4_Recover(void)
{
  g_mpu_fault   = 0U;
  g_mpu_recover = 0U;
  g_mpu_status &= (uint8_t)~(MPU_STATUS_I2C_FAIL | MPU_STATUS_FAULT);
  printf("[传感器] 已恢复\r\n");
}

/* I2C 总线卡死时，手动打几个时钟把总线救回来 */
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

/* 扫一遍 I2C 地址，找出传感器挂在 0x68 还是 0x69 */
static void T4_ScanBus(void)
{
  uint8_t addr;
  T4_BusReset();
  for (addr = 0x08U; addr <= 0x77U; addr++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)((uint16_t)addr << 1), 1U, 5U) == HAL_OK)
    {
      if (addr == 0x68U || addr == 0x69U) g_mpu_addr7 = addr;
    }
  }
}

/* 按扫描结果选地址 */
static void T4_SelectAddr(void)
{
  MPU6050_SetAddr((uint8_t)((uint16_t)g_mpu_addr7 << 1));
}

/* 上电探测传感器，准备采零偏 */
static void T4_Init(void)
{
  MPU6050_CalibReset(&g_mpu_calib);
  g_calib_prep      = 0U;
  g_calib_prep_tick = 0U;

  T4_ScanBus();
  T4_SelectAddr();

  if (MPU6050_Probe(&hi2c1, MPU_I2C_TIMEOUT_MS) != HAL_OK)
  {
    printf("[传感器] 没找到 MPU6050，检查接线\r\n");
    T4_EnterFault();
  }
  else
  {
    printf("[传感器] MPU6050 就绪\r\n");
  }
}

/* 每 20ms 读一次传感器；断线就进安全态，插回自动恢复 */
static void T4_Task(uint32_t now)
{
  if ((now - g_mpu_tick) < MPU_READ_PERIOD_MS) return;
  g_mpu_tick = now;

  if (MPU6050_ReadRaw(&hi2c1, MPU_I2C_TIMEOUT_MS, &g_mpu_raw) != HAL_OK)
  {
    T4_EnterFault();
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
    /* 零偏要在手臂真正停稳时采：先把小臂偏到 82° 消间隙，再回 90° 停稳 */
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
        g_calib_prep = (g_calib_prep == 0U) ? 1U : 2U;
        g_calib_prep_tick = now;
        if (g_calib_prep == 2U) printf("[传感器] 开始采零偏\r\n");
      }
      return;
    }

    if (MPU6050_CalibFeed(&g_mpu_calib, &g_mpu_raw, MPU_CALIB_SAMPLES) != 0U)
    {
      printf("[传感器] 零偏完成\r\n");
    }
    return;
  }

  {
    float tilt_raw = MPU6050_TiltDeg(&g_mpu_calib, &g_mpu_raw, MPU_TILT_SIGN);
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

/* 每 500ms 打印一次大臂的目标角和实测倾角 */
static void T4_Print(uint32_t now)
{
  int tgt10, meas10, err10;
  if ((now - g_mpu_print_tick) < MPU_PRINT_PERIOD_MS) return;
  g_mpu_print_tick = now;
  if (g_mpu_calib.ready == 0U) return;

  tgt10  = (int)(g_last_target_deg[1] * 10.0f + 0.5f);
  meas10 = (int)((SERVO_HOME_DEG + g_mpu_tilt_deg) * 10.0f + 0.5f);
  err10  = meas10 - tgt10;
  if (err10 < 0) err10 = -err10;
  printf("[倾角] 目标=%d 实测=%d 误差=%d (0.1度)\r\n", tgt10, meas10, err10);
}

/* 组装状态字节 */
static uint8_t Proto_StatusByte(uint32_t now)
{
  uint8_t status = g_mpu_status;
  uint8_t i;

  if (g_proto_estop != 0U) status |= PROTO_STS_FAULT;
  if ((g_proto_last_rx != 0U) && ((now - g_proto_last_rx) > PROTO_RX_TIMEOUT_MS))
    status |= PROTO_STS_CMD_TIMEOUT;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    if (g_servos[i].pulse_now != g_servos[i].pulse_target) { status |= PROTO_STS_MOVING; break; }
  }
  if (g_homed == 0U) status |= PROTO_STS_HOMING;
  if (g_manual_hold == 0U) status |= PROTO_STS_MANUAL;
  return status;
}

/* 每 50ms 给电脑上报一次状态 */
static void T5_ReportTask(uint32_t now)
{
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
  (void)CDC_Transmit_FS(frame, len);
}

static void T2_StartMoveFromDeg(const float deg[SERVO_COUNT], uint32_t duration_ms);

/* 收到目标角：四路都设过去，带时长就走插补 */
static void Proto_OnTarget(const int16_t q[4], uint16_t duration, uint8_t profile)
{
  uint8_t i;
  float   deg[SERVO_COUNT];

  g_proto_last_rx = HAL_GetTick();
  if (g_proto_estop != 0U) return;
  if (g_mpu_fault != 0U) return;   /* 传感器坏了，不接受新目标 */

  g_manual_hold = 1U;   /* 有人接管，自动往复让位 */

  for (i = 0U; i < SERVO_COUNT; i++) { deg[i] = (float)q[i] / 10.0f; }

  if ((duration > 0U) && (profile != 0U))
  {
    T2_StartMoveFromDeg(deg, (uint32_t)duration);
  }
  else
  {
    for (i = 0U; i < SERVO_COUNT; i++)
    {
      (void)Servo_SetJointAngle(i, deg[i]);
    }
  }
}

/* 模式指令 */
static void Proto_OnMode(uint8_t mode)
{
  g_proto_last_rx = HAL_GetTick();
  if (mode == 3U)                    /* 清故障 */
  {
    g_proto_estop = 0U;
  }
  else if (mode == 0U)               /* 手动 */
  {
    g_manual_hold = 1U;
  }
  else if (mode == 1U)               /* 自动，恢复往复 */
  {
    g_manual_hold = 0U;
  }
  else if (mode == 2U)               /* 回零 */
  {
    g_manual_hold = 1U;
    g_homed       = 0U;
    Servo_HomeAll();
  }
}

/* 急停：只认 1，解除要走 0x21 的清故障 */
static void Proto_OnEstop(uint8_t stop)
{
  uint8_t i;
  g_proto_last_rx = HAL_GetTick();
  if (stop != 1U) return;
  g_proto_estop = 1U;
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    g_servos[i].pulse_target = g_servos[i].pulse_now;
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

/* 启动一次四轴联动：四路共用同一个时长，所以同起同停 */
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
    (void)Servo_SetJointAngle(i, deg[i]);
    target_us[i] = g_servos[i].pulse_target;
    d = (target_us[i] > start_us[i]) ? (uint32_t)(target_us[i] - start_us[i])
                                     : (uint32_t)(start_us[i] - target_us[i]);
    if (d > max_d_us) max_d_us = d;
  }

  /* 时间太短舵机跟不上，抬到物理极限 */
  min_ms = (max_d_us * 20U) / SERVO_SLEW_US_PER_TICK;
  if (duration_ms < min_ms) duration_ms = min_ms;

  (void)Traj_Start(&g_traj_move, start_us, target_us, duration_ms);
}

/* 每 5ms 推进一拍插补 */
static void T2_Task(uint32_t now)
{
  uint16_t out[TRAJ_AXIS_COUNT];
  uint8_t  i;

  if ((now - g_traj_tick) < TRAJ_TICK_MS) return;
  g_traj_tick = now;
  if (Traj_IsBusy(&g_traj_move) == 0U) return;

  (void)Traj_Step(&g_traj_move, out);
  for (i = 0U; i < SERVO_COUNT; i++)
  {
    g_servos[i].pulse_target = out[i];
    g_servos[i].pulse_now    = out[i];
    Servo_ApplyPulse(&g_servos[i], out[i]);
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

  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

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
  LED_OFF();
  Servo_InitAll();
  g_servo_tick = HAL_GetTick();
  g_led_tick   = g_servo_tick;
  T0_PrintBanner();
  __HAL_RCC_CLEAR_RESET_FLAGS();

  Servo_HomeAll();   /* 上电回零 */
  g_mpu_tick       = g_servo_tick;
  g_mpu_print_tick = g_servo_tick;
  T4_Init();
#if (JOYSTICK_MODE != 0U)
  Joy_Init();
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    T0_KeyTask(now);

    /* 灯：闪烁模式下每 500ms 翻一次 */
    if (g_led_mode == LED_MODE_BLINK)
    {
      if ((now - g_led_tick) >= 500U)
      {
        g_led_tick = now;
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
      }
    }

    /* 每 20ms 推进舵机 */
    if ((now - g_servo_tick) >= SERVO_TICK_MS)
    {
      g_servo_tick = now;
      if (Traj_IsBusy(&g_traj_move) == 0U) Servo_Task();
    }

    T2_Task(now);        /* 插补 */
    T4_Task(now);        /* 传感器 */
    T4_Print(now);
    T5_ReportTask(now);  /* 状态上报 */
#if (JOYSTICK_MODE != 0U)
    Joy_Task(now);       /* 摇杆 */
#endif

    /* 回零完成判定 */
    if (g_homed == 0U)
    {
      if (Servo_AllSettled() != 0U)
      {
        g_homed = 1U;
        g_calib_tick = now;
        printf("[系统] 回零完成\r\n");
      }
    }

    /* 四路往复：没人接管、传感器正常且零偏采完，才自己动 */
    else if ((g_manual_hold == 0U) && (g_mpu_fault == 0U) &&
             (g_mpu_calib.ready != 0U) &&
             (Traj_IsBusy(&g_traj_move) == 0U) &&
             ((now - g_calib_tick) >= SERVO_TICK_MS))
    {
      uint8_t i;
      g_calib_tick = now;

      if (++g_sweep_tick_div >= SERVO_SWEEP_TICK_DIV)
      {
        g_sweep_tick_div = 0U;
        for (i = 0U; i < SERVO_COUNT; i++)
        {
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
      }

      for (i = 0U; i < SERVO_COUNT; i++)
      {
        (void)Servo_SetJointAngle(i, g_sweep_cur[i]);
      }

      if ((g_sweep_print_div++ % 50U) == 0U)
      {
        printf("[往复] Q1=%d Q2=%d Q3=%d Q4=%d (0.1度)\r\n",
               (int)(g_sweep_cur[0] * 10.0f), (int)(g_sweep_cur[1] * 10.0f),
               (int)(g_sweep_cur[2] * 10.0f), (int)(g_sweep_cur[3] * 10.0f));
      }
    }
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

/* 摇杆模块通过这些函数调用舵机，不直接碰本文件的私有变量 */
void App_SetJointAngle(uint8_t idx, float deg)
{
  (void)Servo_SetJointAngle(idx, deg);
}

float App_GetJointAngle(uint8_t idx)
{
  return Servo_PulseToAngle(idx);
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
  g_manual_hold = 1U;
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

/* printf 走串口 */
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
