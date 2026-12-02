/**
  * @file    joystick.h
  * @brief   双摇杆输入（ADC 直接读取）
 * 接线：左摇杆 VRx->PA1 VRy->PA2；右摇杆 VRx->PA3 VRy->PA4
 * 映射：PA1->Q1底座  PA2->Q2大臂  PA3->Q3小臂  PA4->Q4夹爪
 * 按键不使用：推杆即手动，松手静止 5 秒自动回到自动演示。
  */
#ifndef __JOYSTICK_H
#define __JOYSTICK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 摇杆开关：0=关闭  2=驱动四轴 */
#define JOYSTICK_MODE   2U

void Joy_Init(void);
void Joy_Task(uint32_t now);

#ifdef __cplusplus
}
#endif

#endif /* __JOYSTICK_H */
