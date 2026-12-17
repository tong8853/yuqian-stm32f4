#ifndef __MOTOR_PWM_TIM_H
#define __MOTOR_PWM_TIM_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 定时器硬件 PWM（TIM3 四通道）驱动 YL-86（输入低电平有效）
 *
 * ★ 接线要换 4 根线 ★  P8 Camera 排针 8~11 脚（P8-3/4/5/6 旧线拔掉）：
 *   P8-8  PC6 (TIM3_CH1) -> B-2A   左轮前进
 *   P8-9  PC7 (TIM3_CH2) -> B-1A   左轮后退
 *   P8-10 PC8 (TIM3_CH3) -> A-1B   右轮前进
 *   P8-11 PC9 (TIM3_CH4) -> A-1A   右轮后退
 *   循迹不变：L→PB6(P8-13)  C→PE5(P8-14)  R→PE6(P8-15)；VCC→3V3/5V，GND→GND
 *
 * 原理：
 *   四路输出极性设为低有效（TIM_OCPolarity_Low）：
 *     CCR = 0    -> 引脚恒高（不动作/停）
 *     CCR = 1000 -> 引脚恒低（全速）
 *   前进：前进脚 CCR=speed，后退脚 CCR=0；后退反之；停止两脚都 0。
 *
 * 参数：TIM3 在 APB1，定时器时钟 84MHz（42MHz x2）
 *       PSC=84-1 -> 1MHz 计数；ARR=1000-1 -> PWM 1kHz（周期 1ms）；占空比分辨率 0.1%（0~1000）
 * --------------------------------------------------------------- */

#define MOTOR_TIM_PWM_MAX     1000      /* 满速（千分比） */

void MotorTimPwm_Init(void);            /* PC6~PC9 复用 + TIM3 四路 PWM，初始停 */

/* 左/右轮速度 -1000~+1000（千分比）：正=前进，负=后退，0=停（滑行） */
void MotorTimPwm_SetLeft (int16_t speed);
void MotorTimPwm_SetRight(int16_t speed);

void MotorTimPwm_Stop(void);

#endif /* __MOTOR_PWM_TIM_H */
