/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   MPU6050 六轴姿态传感器驱动实现（T4）
  * @note    全部寄存器访问走 STM32 硬件 I2C1（400 kHz），不使用软件模拟 I²C。
  *          任何一次读/写失败都原样返回给调用者，由 main.c 的 T4_Task() 统一进入安全态。
  ******************************************************************************
  */
#include "mpu6050.h"
#include <math.h>

#define MPU_RAD_TO_DEG          57.2957795f
#define MPU_AXIS_LOCK_THRESHOLD 0.05f   /* sin(约 3°)：超过才认为发生了明显转动，用于锁定旋转轴 */
/* 模块侧装于小臂：俯仰转动的叉积落在 Z 轴。自动锁定在动态采样下曾误判为 Y 轴，
 * 导致倾角只剩 ±3°（真值 ±18°）。此安装朝向固定，直接锁定 Z 轴，跳过自动判据。 */
#define MPU_TILT_AXIS_FIXED     2      /* 0=X 1=Y 2=Z */

/* 运行时器件地址：默认 0xD0(0x68)，扫描发现 0x69 时由 MPU6050_SetAddr() 改写 */
static uint8_t s_dev_addr = MPU6050_ADDR_8BIT;

void MPU6050_SetAddr(uint8_t addr8)
{
  s_dev_addr = addr8;
}

uint8_t MPU6050_GetAddr(void)
{
  return s_dev_addr;
}


static HAL_StatusTypeDef MPU6050_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg,
                                          uint8_t val, uint32_t timeout_ms)
{
  return HAL_I2C_Mem_Write(hi2c, s_dev_addr, reg,
                           I2C_MEMADD_SIZE_8BIT, &val, 1U, timeout_ms);
}

HAL_StatusTypeDef MPU6050_Probe(I2C_HandleTypeDef *hi2c, uint32_t timeout_ms)
{
  uint8_t who = 0U;

  /* 1. 先确认总线上确实是该器件（《注意事项》5-4） */
  if (HAL_I2C_Mem_Read(hi2c, s_dev_addr, MPU6050_REG_WHO_AM_I,
                       I2C_MEMADD_SIZE_8BIT, &who, 1U, timeout_ms) != HAL_OK)
  {
    return HAL_ERROR;
  }
  /* 接受兼容芯片 ID: 0x68=MPU6050, 0x70=MPU6500, 0x71/0x98=MPU9250系列。
   * 这些芯片 I2C 地址与寄存器布局兼容, 商家常以 GY-9250/GY-6500 名义发货。 */
  if ((who != MPU6050_WHO_AM_I_VALUE) &&
      (who != MPU6050_WHO_ID_MPU6500) &&
      (who != MPU6050_WHO_ID_MPU9250) &&
      (who != MPU6050_WHO_ID_MPU9250C)) return HAL_ERROR;

  /* 2. 清 SLEEP 位唤醒；随后等内部时钟稳定 */
  if (MPU6050_WriteReg(hi2c, MPU6050_REG_PWR_MGMT_1, 0x00U, timeout_ms) != HAL_OK) return HAL_ERROR;
  HAL_Delay(10U);

  /* 3. 采样率 1 kHz/(7+1) = 125 Hz；加速度 ±2 g；角速度 ±250 °/s；DLPF 关闭 */
  if (MPU6050_WriteReg(hi2c, MPU6050_REG_SMPLRT_DIV,  0x07U, timeout_ms) != HAL_OK) return HAL_ERROR;
  if (MPU6050_WriteReg(hi2c, MPU6050_REG_CONFIG,       0x00U, timeout_ms) != HAL_OK) return HAL_ERROR;
  if (MPU6050_WriteReg(hi2c, MPU6050_REG_GYRO_CONFIG,  0x00U, timeout_ms) != HAL_OK) return HAL_ERROR;
  if (MPU6050_WriteReg(hi2c, MPU6050_REG_ACCEL_CONFIG, 0x00U, timeout_ms) != HAL_OK) return HAL_ERROR;

  return HAL_OK;
}

HAL_StatusTypeDef MPU6050_ReadRaw(I2C_HandleTypeDef *hi2c, uint32_t timeout_ms,
                                  MPU6050_Raw_t *raw)
{
  uint8_t buf[MPU6050_RAW_LEN];

  if (HAL_I2C_Mem_Read(hi2c, s_dev_addr, MPU6050_REG_ACCEL_XOUT_H,
                       I2C_MEMADD_SIZE_8BIT, buf, MPU6050_RAW_LEN, timeout_ms) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 传感器输出为大端：高字节在前 */
  raw->ax   = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
  raw->ay   = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
  raw->az   = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
  raw->temp = (int16_t)(((uint16_t)buf[6]  << 8) | buf[7]);
  raw->gx   = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
  raw->gy   = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
  raw->gz   = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

  return HAL_OK;
}

void MPU6050_CalibReset(MPU6050_Calib_t *cal)
{
  uint8_t i;

  for (i = 0U; i < 6U; i++)
  {
    cal->bias_sum[i] = 0.0f;
    cal->bias[i]     = 0.0f;
  }
  cal->ref[0]   = 0.0f;
  cal->ref[1]   = 0.0f;
  cal->ref[2]   = 1.0f;
  cal->axis     = MPU_TILT_AXIS_FIXED;
  cal->samples  = 0U;
  cal->ready    = 0U;
}

uint8_t MPU6050_CalibFeed(MPU6050_Calib_t *cal, const MPU6050_Raw_t *raw,
                          uint16_t target_samples)
{
  uint8_t i;
  float   norm;

  if (cal->ready != 0U) return 0U;

  cal->bias_sum[0] += (float)raw->ax;
  cal->bias_sum[1] += (float)raw->ay;
  cal->bias_sum[2] += (float)raw->az;
  cal->bias_sum[3] += (float)raw->gx;
  cal->bias_sum[4] += (float)raw->gy;
  cal->bias_sum[5] += (float)raw->gz;
  cal->samples++;

  /* 静止 5~10 秒取均值，不用单次采样（《注意事项》5-5） */
  if (cal->samples < target_samples) return 0U;

  for (i = 0U; i < 6U; i++)
  {
    cal->bias[i] = cal->bias_sum[i] / (float)cal->samples;
  }

  /* 零偏姿态下的重力方向作为角度基准，归一化后供点积使用 */
  norm = sqrtf(cal->bias[0] * cal->bias[0]
             + cal->bias[1] * cal->bias[1]
             + cal->bias[2] * cal->bias[2]);
  if (norm > 1.0f)
  {
    cal->ref[0] = cal->bias[0] / norm;
    cal->ref[1] = cal->bias[1] / norm;
    cal->ref[2] = cal->bias[2] / norm;
  }

  cal->axis  = MPU_TILT_AXIS_FIXED;  /* 固定 Z 轴，不用自动锁定 */
  cal->ready = 1U;
  return 1U;
}

float MPU6050_TiltDeg(MPU6050_Calib_t *cal, const MPU6050_Raw_t *raw, float sign)
{
  float ax, ay, az, norm;
  float cx, cy, cz;
  float rx, ry, rz;
  float dot, crx, cry, crz, cross_axis, mag;
  float a0, a1, a2;

  if (cal->ready == 0U) return 0.0f;

  /* 当前重力方向（加速度原始值本身就是要测的量，故意不减零偏） */
  ax = (float)raw->ax;
  ay = (float)raw->ay;
  az = (float)raw->az;
  norm = sqrtf(ax * ax + ay * ay + az * az);
  if (norm < 1.0f) return 0.0f;

  cx = ax / norm;  cy = ay / norm;  cz = az / norm;
  rx = cal->ref[0]; ry = cal->ref[1]; rz = cal->ref[2];

  dot = rx * cx + ry * cy + rz * cz;
  if (dot >  1.0f) dot =  1.0f;
  if (dot < -1.0f) dot = -1.0f;

  /* 叉积 ref × cur 的方向即转动方向；用 atan2 得到带符号的夹角 */
  crx = ry * cz - rz * cy;
  cry = rz * cx - rx * cz;
  crz = rx * cy - ry * cx;

  if (cal->axis < 0)
  {
    mag = sqrtf(crx * crx + cry * cry + crz * crz);
    if (mag > MPU_AXIS_LOCK_THRESHOLD)
    {
      a0 = fabsf(crx); a1 = fabsf(cry); a2 = fabsf(crz);
      cal->axis = (int8_t)((a2 >= a0 && a2 >= a1) ? 2 : ((a0 >= a1) ? 0 : 1));
    }
  }

  /* 用三维夹角（atan2(|ref×cur|, ref·cur)）而非单一轴分量。
   * 单轴投影假设传感器某轴与机械转轴严格重合；模块手贴在小臂上必然有安装倾角，
   * 投影会按 cos(安装偏差) 压缩读数（实测斜率仅 0.757）。三维夹角与安装朝向无关，
   * 只要 cur 由 ref 绕关节轴旋转得到，结果就是真实关节转角。 */
  (void)cross_axis;
  mag = sqrtf(crx * crx + cry * cry + crz * crz);

  return atan2f(mag, dot) * MPU_RAD_TO_DEG * sign;
}

void MPU6050_GyroBiasRemoved(const MPU6050_Calib_t *cal, const MPU6050_Raw_t *raw,
                             int16_t out[3])
{
  float v[3];
  uint8_t i;

  v[0] = (float)raw->gx - cal->bias[3];
  v[1] = (float)raw->gy - cal->bias[4];
  v[2] = (float)raw->gz - cal->bias[5];

  for (i = 0U; i < 3U; i++)
  {
    if (v[i] >  32767.0f) v[i] =  32767.0f;
    if (v[i] < -32768.0f) v[i] = -32768.0f;
    out[i] = (int16_t)v[i];
  }
}
