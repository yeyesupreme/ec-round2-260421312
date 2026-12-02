/**
  * @file    joystick.c
  * @brief   双摇杆手动控制：ADC 直接读 + 死区 + 限速
  *
  * 为什么不用 HAL 的 ADC 函数：工程里没开 ADC 模块，直接写寄存器最省事。
  * 四个通道 PA1~PA4 各读一次，取平均，减掉中位，过死区，变成 -1~+1，
  * 再乘上速度累加到目标角，最后打包成协议帧发出去。
  */
#include "joystick.h"
#include "main.h"
#include "protocol.h"

#include <stdio.h>
#include <math.h>

#if (JOYSTICK_MODE != 0U)

/* 硬件接线 */
#define JOY_ADC           ADC1
#define JOY_GPIO_PORT     GPIOA
#define JOY_ADC_PINS      (GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4)
#define JOY_SW_PORT       GPIOB
#define JOY_SW_A_PIN      GPIO_PIN_12     /* 左摇杆按键 */
#define JOY_SW_B_PIN      GPIO_PIN_13     /* 右摇杆按键 */
#define JOY_CH_FIRST      1U              /* PA1 = ADC 通道 1 */

/* 可调参数 */
#define JOY_MAX_DPS         112.0f   /* 推到底每秒最多转 112 度 */
#define JOY_DEADBAND        0.12f    /* 死区 12%，防手抖 */
#define JOY_AVG             4U       /* 每通道平均 4 次 */
#define JOY_BOOT_SILENT_MS  1000U    /* 上电先静默 1 秒记中位 */
#define JOY_AUTO_PRESS_MS   100U     /* 双键按住 100ms：切自动演示 */
#define JOY_RECAL_PRESS_MS  2000U    /* 双键按住 2 秒：重标中位 */
#define JOY_IDLE_AUTO_MS    5000U    /* 摇杆静止 5 秒：自动回到自动演示 */
#define JOY_TICK_MS         20U
#define JOY_DT_S            ((float)JOY_TICK_MS / 1000.0f)
#define JOY_ADC_TIMEOUT     20000U   /* ADC 轮询上限，防卡死 */
#define JOY_BEAT_MS         500U     /* 静止时的心跳间隔 */

/* 内部状态 */
static uint16_t s_raw[4]   = {0U, 0U, 0U, 0U};        /* 采样平均值 */
static uint16_t s_mid[4]   = {2048U, 2048U, 2048U, 2048U};  /* 中位 */
static uint32_t s_tick     = 0U;
static uint32_t s_boot     = 0U;

static float    s_deg[4]   = {90.0f, 90.0f, 90.0f, 90.0f};
static uint16_t s_boot_min[4] = {4095U, 4095U, 4095U, 4095U};
static uint16_t s_boot_max[4] = {0U, 0U, 0U, 0U};
static uint8_t  s_axis_bad[4] = {0U, 0U, 0U, 0U};
static uint8_t  s_boot_checked = 0U;
static uint8_t  s_both_pressed = 0U;   /* 两键同按状态机：0松开 1计时 2已切自动 3已标中位 */
static uint32_t s_both_tick    = 0U;   /* 两键同按的计时起点 */
static uint16_t s_mid_snap[4]  = {2048U, 2048U, 2048U, 2048U};  /* 按下瞬间记的中位快照 */
static uint32_t s_act_tick     = 0U;   /* 最后一次推杆的时刻 */

/* ADC1 初始化：时钟、引脚、采样时间、上电校准 */
static void Joy_AdcInit(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint32_t i;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();

  gpio.Pin  = JOY_ADC_PINS;
  gpio.Mode = GPIO_MODE_ANALOG;
  HAL_GPIO_Init(JOY_GPIO_PORT, &gpio);

  gpio.Pin  = JOY_SW_A_PIN | JOY_SW_B_PIN;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(JOY_SW_PORT, &gpio);

  /* ADC 时钟 = PCLK2/6 = 12MHz */
  RCC->CFGR &= ~RCC_CFGR_ADCPRE;
  RCC->CFGR |=  RCC_CFGR_ADCPRE_1;

  /* 采样时间 55.5 周期：电位器阻抗高，采太短读数会被拉低。
   * F1 的 CH1~CH4 在 SMPR1（SMPR2 是给 CH10~CH17 的）。 */
  JOY_ADC->SMPR1 &= ~((7UL << 3) | (7UL << 6) | (7UL << 9) | (7UL << 12));
  JOY_ADC->SMPR1 |=  ((5UL << 3) | (5UL << 6) | (5UL << 9) | (5UL << 12));

  JOY_ADC->SQR1  = 0U;
  JOY_ADC->CR2 &= ~(ADC_CR2_CONT | ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG);
  JOY_ADC->CR2 |=  (7UL << 17) | ADC_CR2_EXTTRIG;

  JOY_ADC->CR2 |= ADC_CR2_ADON;
  for (i = 0U; i < 720U; i++) { __NOP(); }

  JOY_ADC->CR2 |= ADC_CR2_RSTCAL;
  while ((JOY_ADC->CR2 & ADC_CR2_RSTCAL) != 0U) { }

  JOY_ADC->CR2 |= ADC_CR2_CAL;
  while ((JOY_ADC->CR2 & ADC_CR2_CAL) != 0U) { }
}

/* 读一个通道，返回 0~4095；超时就当中位 */
static uint16_t Joy_ReadCh(uint8_t ch)
{
  uint32_t guard = 0U;

  JOY_ADC->SQR3 = (uint32_t)ch;
  JOY_ADC->CR2 |= ADC_CR2_SWSTART;

  while (((JOY_ADC->SR & ADC_SR_EOC) == 0U) && (guard < JOY_ADC_TIMEOUT))
  {
    guard++;
  }

  if ((JOY_ADC->SR & ADC_SR_EOC) == 0U)
  {
    (void)JOY_ADC->DR;
    return 2048U;
  }

  return (uint16_t)(JOY_ADC->DR & 0x0FFFU);
}

/* 归一化到 -1~+1，加死区；死区外的部分重新拉伸回 0~1 让手感连续 */
static float Joy_Norm(int32_t raw, uint16_t mid)
{
  float v = (float)(raw - (int32_t)mid) / 2048.0f;

  if (v >  1.0f) v =  1.0f;
  if (v < -1.0f) v = -1.0f;

  if (v >  JOY_DEADBAND) return (v - JOY_DEADBAND) / (1.0f - JOY_DEADBAND);
  if (v < -JOY_DEADBAND) return (v + JOY_DEADBAND) / (1.0f - JOY_DEADBAND);
  return 0.0f;
}

/* 两个摇杆按键同时按住：短按切自动，长按重标中位。单按任一键无反应。
 * 按下瞬间先记一份摇杆位置快照，2 秒后才写回中位——避免按按钮时手碰歪摇杆标错。 */
static void Joy_KeyTask(uint32_t now)
{
  uint8_t a = (HAL_GPIO_ReadPin(JOY_SW_PORT, JOY_SW_A_PIN) == GPIO_PIN_RESET) ? 0U : 1U;
  uint8_t b = (HAL_GPIO_ReadPin(JOY_SW_PORT, JOY_SW_B_PIN) == GPIO_PIN_RESET) ? 0U : 1U;
  uint8_t i;

  if ((a == 0U) && (b == 0U))
  {
    if (s_both_pressed == 0U)
    {
      /* 刚按下：记时间 + 记中位快照（此时手还没碰歪摇杆） */
      s_both_pressed = 1U;
      s_both_tick = now;
      for (i = 0U; i < 4U; i++) { s_mid_snap[i] = s_raw[i]; }
    }
    else if ((s_both_pressed == 1U) && ((now - s_both_tick) >= JOY_AUTO_PRESS_MS))
    {
      App_SetManualHold(0U);     /* 0 = 恢复自动往复 */
      s_both_pressed = 2U;
    }
    else if ((s_both_pressed == 2U) && ((now - s_both_tick) >= JOY_RECAL_PRESS_MS))
    {
      /* 按住满 2 秒：把快照写回中位，重新归零 */
      for (i = 0U; i < 4U; i++) { s_mid[i] = s_mid_snap[i]; }
      s_both_pressed = 3U;
    }
  }
  else
  {
    if (s_both_pressed != 0U)
    {
      /* 刚松开：把目标角同步到当前实际角度，
       * 避免按键时碰歪摇杆留下的偏差在下一拍立刻推动舵机 */
      for (i = 0U; i < 4U; i++) { s_deg[i] = App_GetJointAngle(i); }
    }
    s_both_pressed = 0U;         /* 松开任一键就复位 */
  }
}

/* 把四路目标角打包成 0x20 帧交给协议层，和电脑发来的格式完全一样 */
static void Joy_SendTargetFrame(const float deg[4])
{
  uint8_t  f[16];
  uint16_t idx = 0U;
  uint8_t  i;
  uint32_t primask;

  f[idx++] = PROTO_SOF;
  f[idx++] = PROTO_MSG_TARGET;
  f[idx++] = 11U;

  for (i = 0U; i < 4U; i++)
  {
    int16_t v = (int16_t)((deg[i] * 10.0f) + ((deg[i] >= 0.0f) ? 0.5f : -0.5f));
    f[idx++] = (uint8_t)((uint16_t)v & 0xFFU);
    f[idx++] = (uint8_t)((uint16_t)v >> 8);
  }
  f[idx++] = 0U;
  f[idx++] = 0U;
  f[idx++] = 0U;

  {
    uint8_t crc = Proto_CRC8(f, (uint32_t)idx);
    f[idx++] = crc;
  }

  /* 协议接收状态机是共享的，USB 中断也会用它，整帧喂进去时要关中断防交叉 */
  primask = __get_PRIMASK();
  __disable_irq();
  Proto_FeedBytes(f, (uint32_t)idx);
  __set_PRIMASK(primask);
}

/* 手没推杆时发心跳，避免 3 秒超时报警，又不覆盖别人的目标角 */
static void Joy_KeepAlive(uint32_t now)
{
  static uint32_t s_beat_tick = 0U;
  static uint8_t  s_seq       = 0U;
  uint8_t  f[5];
  uint32_t primask;

  if ((now - s_beat_tick) < JOY_BEAT_MS) return;
  s_beat_tick = now;

  f[0] = PROTO_SOF;
  f[1] = PROTO_MSG_HEARTBEAT;
  f[2] = 1U;
  f[3] = s_seq++;
  f[4] = Proto_CRC8(f, 4U);

  primask = __get_PRIMASK();
  __disable_irq();
  Proto_FeedBytes(f, 5U);
  __set_PRIMASK(primask);
}

void Joy_Init(void)
{
  Joy_AdcInit();
  s_boot = HAL_GetTick();
  s_tick = s_boot;
  /* 上电默认让自动往复先跑；真正推摇杆时发的 0x20 帧才会接管并停掉往复 */
}

void Joy_Task(uint32_t now)
{
  uint8_t  i;
  uint8_t  k;
  uint32_t sum[4];

  if ((now - s_tick) < JOY_TICK_MS) return;
  s_tick = now;

  /* 1. 四通道采样，每通道平均 4 次 */
  for (i = 0U; i < 4U; i++)
  {
    sum[i] = 0U;
    for (k = 0U; k < JOY_AVG; k++)
    {
      sum[i] += Joy_ReadCh((uint8_t)(JOY_CH_FIRST + i));
    }
    sum[i] /= JOY_AVG;
    s_raw[i] = (uint16_t)sum[i];
  }

  /* 2. 上电静默期只记中位，不驱动 */
  if ((now - s_boot) < JOY_BOOT_SILENT_MS)
  {
    for (i = 0U; i < 4U; i++)
    {
      s_mid[i] = s_raw[i];
      if (s_raw[i] < s_boot_min[i]) { s_boot_min[i] = s_raw[i]; }
      if (s_raw[i] > s_boot_max[i]) { s_boot_max[i] = s_raw[i]; }
    }
    return;
  }

  /* 3. 静默期结束判一次断线：整段时间都贴着极值才算断线，
   *    正常推到底虽然也是极值，但不会"一上电就恒定在极值"。 */
  if (s_boot_checked == 0U)
  {
    s_boot_checked = 1U;
    for (i = 0U; i < 4U; i++)
    {
      if ((s_boot_min[i] >= 4090U) || (s_boot_max[i] <= 5U))
      {
        s_axis_bad[i] = 1U;
      }
    }
  }

  /* 4. 归一化、按键、积分成目标角 */
  {
    float n[4];
    for (i = 0U; i < 4U; i++)
    {
      n[i] = (s_axis_bad[i] != 0U) ? 0.0f : Joy_Norm((int32_t)sum[i], s_mid[i]);
    }

    Joy_KeyTask(now);

    /* 两键手势期间（切自动 / 重标中位）按按钮必然碰歪摇杆，
     * 此时若照常发 0x20 帧，Proto_OnTarget 会把 g_manual_hold 立刻改回 1，
     * 刚切好的自动模式当场被撤销——所以手势期间只发心跳，不发目标。 */
    if (s_both_pressed != 0U)
    {
      Joy_KeepAlive(now);
      return;
    }

    if (App_IsEstop() == 0U)
    {
      uint8_t pushed = 0U;
      for (i = 0U; i < 4U; i++)
      {
        float lo;
        float hi;
        if (fabsf(n[i]) < 0.001f)
        {
          s_deg[i] = App_GetJointAngle(i);   /* 静止时跟上当前角，避免一推就跳 */
          continue;
        }
        s_deg[i] += n[i] * JOY_MAX_DPS * JOY_DT_S;
        App_GetLimit(i, &lo, &hi);
        if (s_deg[i] < lo) s_deg[i] = lo;
        if (s_deg[i] > hi) s_deg[i] = hi;
        pushed = 1U;
      }

      if (pushed != 0U) { Joy_SendTargetFrame(s_deg); }
      else              { Joy_KeepAlive(now); }

      /* 手离开摇杆超过 5 秒：自动回到自动演示。
       * 摇杆一直在动就不触发，所以手动操作时不会被打断。 */
      if (pushed != 0U)
      {
        s_act_tick = now;
      }
      else if ((now - s_act_tick) >= JOY_IDLE_AUTO_MS)
      {
        App_SetManualHold(0U);
      }
    }
  }
}

#else  /* JOYSTICK_MODE == 0：空实现 */

void Joy_Init(void) { }
void Joy_Task(uint32_t now) { (void)now; }

#endif
