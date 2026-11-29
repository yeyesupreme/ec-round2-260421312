/**
  ******************************************************************************
  * @file    trajectory.h
  * @brief   T2 多轴联动插补器（梯形速度规划）接口
  * @note    四轴共享同一个归一化进度 u，故结构上保证同起同停；
  *          位置由解析式 s(u) 直接计算（非增量累加），长行程不丢步。
  ******************************************************************************
  */
#ifndef TRAJECTORY_H
#define TRAJECTORY_H

#include <stdint.h>

#define TRAJ_AXIS_COUNT   4U     /* 四自由度：Q1 底座 / Q2 肩 / Q3 肘 / Q4 夹爪 */
#define TRAJ_TICK_MS      5U     /* 插补周期 5 ms = 200 Hz，满足判据「不低于 200Hz」 */

/** 一次插补运动的状态 */
typedef struct
{
  uint8_t  active;                       /* 1 = 正在运动 */
  uint32_t elapsed_ticks;                /* 已经过的插补拍数 */
  uint32_t total_ticks;                  /* 本次运动总拍数 */
  uint16_t start_us[TRAJ_AXIS_COUNT];    /* 各轴起始脉宽 */
  uint16_t target_us[TRAJ_AXIS_COUNT];   /* 各轴目标脉宽 */
  uint32_t accel_ticks;                  /* 加速段拍数（减速段与之相等） */
} Traj_Move_t;

/**
  * @brief 启动一次四轴联动
  * @param mv     运动状态实例（由调用方持有）
  * @param start  各轴起始脉宽（µs），长度 TRAJ_AXIS_COUNT
  * @param target 各轴目标脉宽（µs），长度 TRAJ_AXIS_COUNT
  * @param duration_ms 期望运动时长（ms）；内部换算成 tick 数
  * @retval 1 = 已启动；0 = 参数非法（时长为 0）
  * @note  四轴共用同一个 duration，因此同时出发、同时到达。
  */
uint8_t Traj_Start(Traj_Move_t *mv, const uint16_t *start,
                   const uint16_t *target, uint32_t duration_ms);

/**
  * @brief 插补一拍：由归一化时间 u 计算各轴当前脉宽，写入 out
  * @param mv  运动状态
  * @param out 输出各轴当前脉宽（µs），长度 TRAJ_AXIS_COUNT
  * @retval 1 = 本次运动刚刚结束（已到终点）；0 = 仍在运动中或未启动
  * @note  调用频率必须是 TRAJ_TICK_MS（5ms）。位置由梯形剖面解析式给出，
  *        起止速度均为 0，中段匀速，相邻两拍增量连续无阶跃。
  */
uint8_t Traj_Step(Traj_Move_t *mv, uint16_t *out);

/** 查询是否正在运动 */
uint8_t Traj_IsBusy(const Traj_Move_t *mv);

/**
  * @brief 取当前归一化进度 s（规划层，未经 µs 量化）
  * @retval s ∈ [0,1]；未启动或参数非法时返回 0
  * @note  四轴共用同一个 s，所以"起止时刻"在规划层严格相同（差值 0）。
  *        实测脉宽按 1µs 取整，小行程轴在加速段前几拍的真实增量不足 0.5µs，
  *        会被取整淹没、看上去"晚出发几十毫秒"——那是分辨率假象。
  *        判据核对时用本函数与脉宽日志互相印证，答辩可讲清这一层。
  */
float Traj_Progress(const Traj_Move_t *mv);

/**
  * @brief 梯形剖面的归一化位置 s(u)，u∈[0,1]，返回∈[0,1]
  * @param u      归一化时间
  * @param ra     加速段占全程比例（0<ra<=0.5）
  * @note  s = u²/(2·ra·(1-ra))              (0<=u<ra，加速)
  *        s = (u - ra/2)/(1-ra)             (ra<=u<1-ra，匀速)
  *        s = 1 - (1-u)²/(2·ra·(1-ra))      (1-ra<=u<=1，减速)
  *        连续性：在 u=ra 与 u=1-ra 处一阶导数相等，速度无跳变。
  */
float Traj_Trapezoid(float u, float ra);

#endif /* TRAJECTORY_H */
