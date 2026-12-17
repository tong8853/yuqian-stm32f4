#ifndef __KEY_H
#define __KEY_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 4 个用户按键（原理图 02-KEY_LED 页）：
 *   一端接 GND，一端经 10K 上拉到 VDD3V3（芯片内部再开上拉输入）
 *   按下 = 低电平
 *     板上 KEY1 (S1) -> PA0   （原理图网标 KEY0）
 *     板上 KEY2 (S2) -> PE2   （原理图网标 KEY1）
 *     板上 KEY3 (S3) -> PE3   （原理图网标 KEY2）
 *     板上 KEY4 (S4) -> PE4   （原理图网标 KEY3）
 * --------------------------------------------------------------- */

#define KEY_NUM     4

#define KEY1        0       /* PA0 */
#define KEY2        1       /* PE2 */
#define KEY3        2       /* PE3 */
#define KEY4        3       /* PE4 */

void KEY_Init(void);            /* 上拉输入 */

/* 单个按键是否按下：1=按下，0=松开 */
uint8_t KEY_IsPressed(uint8_t key);

/* 一次扫描全部按键：bit0~bit3 对应 KEY1~KEY4，1=按下
 * 例：KEY2 和 KEY4 同时按下 -> 返回值 0x0A */
uint8_t KEY_Scan(void);

#endif /* __KEY_H */
