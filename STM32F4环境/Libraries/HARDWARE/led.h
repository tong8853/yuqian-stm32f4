#ifndef __LED_H
#define __LED_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 板载 4 颗 LED（原理图 02-KEY_LED 页）：
 *   阳极经 330R 接 VDD3V3，阴极接 GPIO —— 低电平点亮
 *     D1 -> PF9     D2 -> PF10    D3 -> PE13    D4 -> PE14
 * --------------------------------------------------------------- */

#define LED_NUM     4

#define LED_D1      0       /* PF9  */
#define LED_D2      1       /* PF10 */
#define LED_D3      2       /* PE13 */
#define LED_D4      3       /* PE14 */

void LED_Init(void);            /* 4 颗灯配成推挽输出，上电全灭 */
void LED_On(uint8_t led);       /* 点亮指定灯 */
void LED_Off(uint8_t led);      /* 熄灭指定灯 */
void LED_Toggle(uint8_t led);   /* 翻转指定灯 */
void LED_AllOn(void);           /* 全部点亮 */
void LED_AllOff(void);          /* 全部熄灭 */

#endif /* __LED_H */
