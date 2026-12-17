#ifndef __TRACK_H
#define __TRACK_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 红外循迹模块（3 路红外对管 L / C / R，模块丝印 VCC L C R GND）
 *
 * 电平（输入悬空，模块 OUT 自己会输出高低）：
 *   收到反射光（白底）  -> OUT 低电平 0，模块上对应红色 LED 亮
 *   没收到反射光（黑线）-> OUT 高电平 1，红色 LED 灭
 *   => 读到 1 = 对着黑线；读到 0 = 白底
 *   调试：先把模块压黑线上拧电位器让对应 LED 灭、离开黑线 LED 亮
 *
 * 开发板接线：从 P8 Camera 排针任取 3 脚（1=VDD3V3, 2=GND），这里选 13、14、15 脚
 *   L -> PB6  (网标 DCMI_D5, P8-13)
 *   C -> PE5  (网标 DCMI_D6, P8-14)
 *   R -> PE6  (网标 DCMI_D7, P8-15)
 *   VCC -> 3V3/5V, GND -> GND（模块上电后红灯常亮，属正常）
 * --------------------------------------------------------------- */

#define TRACK_L_PORT        GPIOB
#define TRACK_L_PIN         GPIO_Pin_6          /* PB6 */

#define TRACK_C_PORT        GPIOE
#define TRACK_C_PIN         GPIO_Pin_5          /* PE5 */

#define TRACK_R_PORT        GPIOE
#define TRACK_R_PIN         GPIO_Pin_6          /* PE6 */

void Track_Init(void);          /* 3 个引脚配成浮空输入 */

uint8_t Track_L(void);          /* 1=黑线, 0=白底 */
uint8_t Track_C(void);
uint8_t Track_R(void);

/* 一次读三路: bit2=左, bit1=中, bit0=右 */
uint8_t Track_Read(void);

#endif /* __TRACK_H */
