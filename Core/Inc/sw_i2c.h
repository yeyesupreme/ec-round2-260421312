/**
  ******************************************************************************
  * @file    sw_i2c.h
  * @brief   软件模拟 I2C（PB6=SCL / PB7=SDA），替代死锁的 STM32F1 硬件 I2C1
  * @note    STM32F1 硬件 I2C 在从机无应答时会卡在 BUSY，发出 START 后 SB 永不置位，
  *          只能断电恢复。实测模块与接线都正常（软件模拟能读到 WHO=0x70），
  *          故 MPU6050 通信全部改走本驱动。电气层仍是开漏 + 外部上拉，与硬件 I2C 一致。
  ******************************************************************************
  */
#ifndef SW_I2C_H
#define SW_I2C_H

#include "main.h"
#include <stdint.h>

/** 把 PB6/PB7 配成开漏输出，并释放总线（SDA/SCL 都拉高） */
void SW_I2C_Init(void);

/**
 * @brief 探测某个 8 位地址是否有器件应答
 * @param dev_addr8 7 位地址左移 1 位后的值（如 0x68 -> 0xD0）
 * @note  trials / timeout_ms 仅为兼容 HAL 调用形式而保留，本驱动固定时序
 */
HAL_StatusTypeDef SW_I2C_IsDeviceReady(uint16_t dev_addr8,
                                       uint32_t trials, uint32_t timeout_ms);

/** 从寄存器读 len 字节：START -> 写地址 -> 写 reg -> 重复 START -> 读 -> STOP */
HAL_StatusTypeDef SW_I2C_MemRead(uint16_t dev_addr8, uint8_t reg,
                                 uint8_t *buf, uint16_t len);

/** 写单个寄存器：START -> 写地址 -> 写 reg -> 写 val -> STOP */
HAL_StatusTypeDef SW_I2C_MemWrite(uint16_t dev_addr8, uint8_t reg, uint8_t val);

#endif /* SW_I2C_H */
