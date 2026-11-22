/**
  ******************************************************************************
  * @file    mpu6050.h
  * @brief   MPU6050 六轴姿态传感器驱动（T4）
  * @note    传输层固定为 STM32 硬件 I2C1（PB6=SCL / PB7=SDA，400 kHz）。
  *          本文件只负责寄存器访问、静止零偏与倾角解算；
  *          NAK / 超时 / 断线的故障安全态由 main.c 的 T4_Task() 处理。
  ******************************************************************************
  */
#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"
#include <stdint.h>

/* ---------- 器件地址与寄存器（任务书配套《注意事项》5-2） ---------- */
#define MPU6050_ADDR_7BIT        0x68U  /* AD0 接地时的 7 位地址 */
#define MPU6050_ADDR_8BIT        0xD0U  /* HAL 要求把 7 位地址左移一位：0x68 << 1 */
#define MPU6050_WHO_AM_I_VALUE   0x68U  /* WHO_AM_I 寄存器固定返回值 */
#define MPU6050_WHO_ID_MPU6500  0x70U  /* MPU6500 兼容片 (GY-6500/GY-9250 常见) */
#define MPU6050_WHO_ID_MPU9250  0x71U  /* MPU9250 */
#define MPU6050_WHO_ID_MPU9250C 0x98U  /* MPU9250 克隆片 */
#define MPU6050_RAW_LEN          14U    /* 一次读 ACCEL_XOUT_H 起 14 字节 */

#define MPU6050_REG_SMPLRT_DIV   0x19U
#define MPU6050_REG_CONFIG       0x1AU
#define MPU6050_REG_GYRO_CONFIG  0x1BU
#define MPU6050_REG_ACCEL_CONFIG 0x1CU
#define MPU6050_REG_PWR_MGMT_1   0x6BU
#define MPU6050_REG_WHO_AM_I     0x75U
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU

/** 一次读回的原始数据：加速度 3 轴 + 温度 + 角速度 3 轴，均为大端 int16 */
typedef struct
{
  int16_t ax;
  int16_t ay;
  int16_t az;
  int16_t temp;
  int16_t gx;
  int16_t gy;
  int16_t gz;
} MPU6050_Raw_t;

/**
  * @brief 静止零偏与安装姿态基准
  * @note  ref[] 是校准时归一化后的重力方向；倾角用「当前重力向量与 ref 的夹角」求出，
  *        因此不需要事先知道模块贴在哪一面、哪个轴对准转轴（安装朝向自适应）。
  *        axis 在第一次明显转动时自动锁定为旋转轴主分量，之后保持不变。
  */
typedef struct
{
  float    bias_sum[6];   /* ax ay az gx gy gz 累加和 */
  float    bias[6];       /* 静止均值 */
  float    ref[3];        /* 归一化后的零偏重力方向 */
  int8_t   axis;          /* 0=X 1=Y 2=Z；-1=尚未锁定 */
  uint16_t samples;       /* 已累积的样本数 */
  uint8_t  ready;         /* 1 = 零偏完成 */
} MPU6050_Calib_t;

/**
  * @brief 设置实际使用的 8 位器件地址（7 位地址左移 1 位）
  * @note  AD0 接地 -> 0xD0(0x68)；AD0 拉高 -> 0xD2(0x69)。
  *        由 main.c 的总线扫描结果自动选择，避免硬编码地址导致整条链路读不通。
  */
void MPU6050_SetAddr(uint8_t addr8);
uint8_t MPU6050_GetAddr(void);

/**
  * @brief 探测器件并写入工作配置：唤醒、1 kHz/(7+1)=125 Hz 采样、±2 g、±250 °/s
  * @retval HAL_OK 表示 WHO_AM_I 正确且配置写入成功；其余值即 I²C 故障（NAK / 超时 / 断线）
  */
HAL_StatusTypeDef MPU6050_Probe(I2C_HandleTypeDef *hi2c, uint32_t timeout_ms);

/**
  * @brief 一次读 14 字节，取出加速度与角速度（《注意事项》5-3：不必逐寄存器读）
  */
HAL_StatusTypeDef MPU6050_ReadRaw(I2C_HandleTypeDef *hi2c, uint32_t timeout_ms,
                                  MPU6050_Raw_t *raw);

/** 清零偏状态机，准备重新校准 */
void MPU6050_CalibReset(MPU6050_Calib_t *cal);

/**
  * @brief 喂入一帧静止采样，达到 target_samples 后计算均值与姿态基准
  * @retval 1 = 本次刚好完成校准；0 = 仍在累积
  */
uint8_t MPU6050_CalibFeed(MPU6050_Calib_t *cal, const MPU6050_Raw_t *raw,
                          uint16_t target_samples);

/**
  * @brief 求相对校准姿态的有符号倾角（°）
  * @param sign +1/-1：模块装反导致倾角方向相反时只改这个宏，不改算法
  * @note  用 atan2(cross·axis, dot) 而非 acos(dot)：天然带正负号，
  *        且能自动适配任意安装朝向；axis 由第一次明显转动自动锁定。
  */
float MPU6050_TiltDeg(MPU6050_Calib_t *cal, const MPU6050_Raw_t *raw, float sign);

/** 输出扣除零偏后的角速度原始值（体现「读取加速度与角速度」并做过零偏校准） */
void MPU6050_GyroBiasRemoved(const MPU6050_Calib_t *cal, const MPU6050_Raw_t *raw,
                             int16_t out[3]);

#endif /* MPU6050_H */
