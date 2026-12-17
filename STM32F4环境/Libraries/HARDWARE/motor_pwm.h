#ifndef __MOTOR_PWM_H
#define __MOTOR_PWM_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 软件 PWM：把 YL-86 的"全速 / 停"细化成 0~10 档占空比（只控前进方向）
 *
 *   周期 = 10ms（10 个 1ms 节拍，满足课件"周期 < 20ms"）
 *   分辨率 = 1 个节拍 = 10% 占空比
 *   占空比 d 档：一个周期里前 d ms 驱动前进，其余时间两脚拉高（不驱动，滑行）
 *
 *   用法（和 main.c 的 10ms 控制帧配合）：
 *       MotorPwm_Init();
 *       每 10ms：MotorPwm_SetDuty(left, right);    // 0~10 档
 *       for (phase = 0; phase < MOTOR_PWM_STEPS; phase++) {
 *           MotorPwm_Step(phase);                  // 1ms 输出
 *           Mdelay_Lib(1);                         // 等 1ms
 *       }
 * --------------------------------------------------------------- */

#define MOTOR_PWM_STEPS     10          /* 一个 PWM 周期 10 个 1ms 节拍 */

void MotorPwm_Init(void);               /* 内部调 Motor_Init()，占空比清 0 */

/* 设左右轮前进占空比，0~10 档（>10 按 10 处理） */
void MotorPwm_SetDuty(uint8_t left, uint8_t right);

/* 输出第 phase 拍（0~9）：phase < duty 则驱动前进，否则两脚拉高停止 */
void MotorPwm_Step(uint8_t phase);

#endif /* __MOTOR_PWM_H */
