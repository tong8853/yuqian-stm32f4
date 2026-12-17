#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 直流电机 + YL-86 驱动模块（两路 H 桥，输入低电平有效）
 *
 * 实测（引脚接 GND 时的动作，其余脚悬空/高电平不动作）：
 *   排针 B-1A 接 GND -> 左轮 后转
 *   排针 B-2A 接 GND -> 左轮 前转
 *   排针 A-1A 接 GND -> 右轮 后转
 *   排针 A-1B 接 GND -> 右轮 前转
 * 所以：某个方向脚输出 0 -> 该轮往这个方向转；输出 1 -> 不动作；
 *       同一轮的前进/后退脚都输出 1 -> 停。
 *       （两个都拉低会同时导通，别这么写）
 *
 * YL-86 6P 排针:  B-1A  B-2A  GND  VCC  A-1A  A-1B
 * 开发板接线（原理图 P8 Camera 排针：1=VDD3V3, 2=GND, 信号从 3 脚起；
 *   课件里的 Camera n 就是 P8 的第 n 脚）：
 *   B-1A(左后退) -> PB7  (DCMI_VSYNC, P8-3)
 *   B-2A(左前进) -> PD6  (DCMI_SCL,   P8-4)
 *   A-1A(右后退) -> PA4  (DCMI_HREF,  P8-5)
 *   A-1B(右前进) -> PD7  (DCMI_SDA,   P8-6)
 * --------------------------------------------------------------- */

#define MOTOR_LEFT_FWD_PORT     GPIOD
#define MOTOR_LEFT_FWD_PIN      GPIO_Pin_6      /* PD6 = B-2A 左轮前进 */

#define MOTOR_LEFT_BWD_PORT     GPIOB
#define MOTOR_LEFT_BWD_PIN      GPIO_Pin_7      /* PB7 = B-1A 左轮后退 */

#define MOTOR_RIGHT_FWD_PORT    GPIOD
#define MOTOR_RIGHT_FWD_PIN     GPIO_Pin_7      /* PD7 = A-1B 右轮前进 */

#define MOTOR_RIGHT_BWD_PORT    GPIOA
#define MOTOR_RIGHT_BWD_PIN     GPIO_Pin_4      /* PA4 = A-1A 右轮后退 */

void Motor_Init(void);          /* 4 个引脚推挽输出，初始全高 = 停止 */

void Motor_Stop(void);          /* 两轮停 */
void Motor_GoUp(void);          /* 前进：两轮都前转 */
void Motor_GoBack(void);        /* 后退：两轮都后转 */
void Motor_TurnLeft(void);      /* 左转：左轮后转 + 右轮前转（原地转） */
void Motor_TurnRight(void);     /* 右转：左轮前转 + 右轮后转（原地转） */

/* 差速示例（课件 v2）：右轮全速前进，左轮 8ms 前进 + 2ms 停止（占空比 80%）。
 * 一个周期 10ms，需在 while(1) 里反复调用才会持续输出。 */
void Motor_GoUp_v2(void);

/* ---- 单轮直接控制（给软件 PWM 等上层用）----
 * dir: +1 前进, -1 后退, 0 停止（两脚都高） */
void Motor_LeftWheel(int8_t dir);
void Motor_RightWheel(int8_t dir);

#endif /* __MOTOR_H */
