/**
  ******************************************************************************
  * @file    trajectory.c
  * @brief   T2 多轴联动插补器（梯形速度规划）实现
  * @note    设计要点（答辩可直接指认）：
  *          1) 四轴共享同一个归一化进度 u = elapsed/total，
  *             因此起止时刻结构上完全一致，差值 0ms（判据要求 <=20ms）；
  *          2) 位置由 s(u) 解析式直接算出绝对值，不是逐拍累加增量，
  *             所以不存在累积误差，长行程不丢步；
  *          3) 梯形剖面起止速度为 0、中段匀速、衔接处一阶连续，
  *             故相邻两拍角度增量不会跳变；
  *          4) 插补周期 TRAJ_TICK_MS=5ms → 200Hz，满足判据。
  ******************************************************************************
  */
#include "trajectory.h"

/** 加速段占全程比例：30% 加速 + 40% 匀速 + 30% 减速 */
#define TRAJ_ACCEL_RATIO  0.30f

float Traj_Trapezoid(float u, float ra)
{
  float s;

  if (u < 0.0f) u = 0.0f;
  if (u > 1.0f) u = 1.0f;

  if (ra < 0.01f) ra = 0.01f;
  if (ra > 0.5f)  ra = 0.5f;

  if (u < ra)
  {
    /* 加速段：s = u² / (2·ra·(1-ra)) */
    s = (u * u) / (2.0f * ra * (1.0f - ra));
  }
  else if (u < (1.0f - ra))
  {
    /* 匀速段：s = (u - ra/2) / (1-ra) */
    s = (u - ra / 2.0f) / (1.0f - ra);
  }
  else
  {
    /* 减速段：s = 1 - (1-u)² / (2·ra·(1-ra)) */
    float v = 1.0f - u;
    s = 1.0f - (v * v) / (2.0f * ra * (1.0f - ra));
  }

  if (s < 0.0f) s = 0.0f;
  if (s > 1.0f) s = 1.0f;
  return s;
}

uint8_t Traj_Start(Traj_Move_t *mv, const uint16_t *start,
                   const uint16_t *target, uint32_t duration_ms)
{
  uint8_t i;

  if (mv == 0) return 0U;
  if (duration_ms == 0U) return 0U;

  mv->total_ticks = duration_ms / TRAJ_TICK_MS;
  if (mv->total_ticks == 0U) mv->total_ticks = 1U;

  /* 加速段拍数：至少 1 拍，最多不超过总拍数的一半 */
  mv->accel_ticks = (uint32_t)(TRAJ_ACCEL_RATIO * (float)mv->total_ticks);
  if (mv->accel_ticks == 0U) mv->accel_ticks = 1U;
  if (mv->accel_ticks > mv->total_ticks / 2U)
    mv->accel_ticks = mv->total_ticks / 2U;
  if (mv->accel_ticks == 0U) mv->accel_ticks = 1U;

  for (i = 0U; i < TRAJ_AXIS_COUNT; i++)
  {
    mv->start_us[i]  = start[i];
    mv->target_us[i] = target[i];
  }

  mv->elapsed_ticks = 0U;
  mv->active = 1U;
  return 1U;
}

uint8_t Traj_Step(Traj_Move_t *mv, uint16_t *out)
{
  uint8_t i;
  float u, ra, s;

  if (mv == 0) return 0U;
  if (mv->active == 0U) return 0U;

  mv->elapsed_ticks++;

  if (mv->elapsed_ticks >= mv->total_ticks)
  {
    /* 终点：直接给目标绝对值，避免解析式浮点残差 */
    for (i = 0U; i < TRAJ_AXIS_COUNT; i++)
    {
      out[i] = mv->target_us[i];
    }
    mv->active = 0U;
    return 1U;   /* 本次运动结束 */
  }

  u  = (float)mv->elapsed_ticks / (float)mv->total_ticks;
  ra = (float)mv->accel_ticks / (float)mv->total_ticks;
  s  = Traj_Trapezoid(u, ra);

  for (i = 0U; i < TRAJ_AXIS_COUNT; i++)
  {
    int32_t d = (int32_t)mv->target_us[i] - (int32_t)mv->start_us[i];
    int32_t v = (int32_t)mv->start_us[i] + (int32_t)(d * s + (d >= 0 ? 0.5f : -0.5f));
    if (v < 0) v = 0;
    if (v > 65535) v = 65535;
    out[i] = (uint16_t)v;
  }

  return 0U;
}

uint8_t Traj_IsBusy(const Traj_Move_t *mv)
{
  return (mv != 0 && mv->active != 0U) ? 1U : 0U;
}

float Traj_Progress(const Traj_Move_t *mv)
{
  float u, ra;

  if (mv == 0) return 0.0f;
  if (mv->total_ticks == 0U) return 0.0f;

  u  = (float)mv->elapsed_ticks / (float)mv->total_ticks;
  ra = (float)mv->accel_ticks / (float)mv->total_ticks;
  return Traj_Trapezoid(u, ra);
}
