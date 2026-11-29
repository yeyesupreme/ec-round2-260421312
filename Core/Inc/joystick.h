/**
  ******************************************************************************
  * @file    joystick.h
  * @brief   双摇杆手动示教输入（ADC 寄存器直驱，不依赖 HAL ADC 驱动）
  ******************************************************************************
  * 硬件：两个 KY-023 双轴摇杆
  *       左摇杆 GND/3.3V/VRx->PA1/VRy->PA2/SW->PB12
  *       右摇杆 GND/3.3V/VRx->PA3/VRy->PA4/SW->PB13
  * 映射：PA1->Q1底座  PA2->Q2大臂  PA3->Q3小臂  PA4->Q4夹爪
  ******************************************************************************
  */
#ifndef __JOYSTICK_H
#define __JOYSTICK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 摇杆总开关（与本工程 CALIB_MODE / SWEEP_TARGET 同一风格，改一个数字即切换）
 * 0 = 关闭：不采样、不驱动，行为与加摇杆之前的固件完全一致（恢复四路往复演示）
 * 1 = 只读：只采 ADC 并写调试变量，绝不调用舵机接口——接线接错机械臂也不会动
 * 2 = 驱动：四轴手动示教
 */
#define JOYSTICK_MODE   2U

void Joy_Init(void);
void Joy_Task(uint32_t now);

#ifdef __cplusplus
}
#endif

#endif /* __JOYSTICK_H */
