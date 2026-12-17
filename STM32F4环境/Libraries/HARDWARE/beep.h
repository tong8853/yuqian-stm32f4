#ifndef __BEEP_H
#define __BEEP_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 蜂鸣器（原理图 02-KEY_LED 页）：
 *   PF8 -> R39(1K) -> Q1(S8050 NPN) 基极，发射极接地，
 *   集电极接 LS2 到 VCC5V
 *   => BEEP 高电平导通 = 响，低电平截止 = 不响
 * --------------------------------------------------------------- */

void BEEP_Init(void);           /* PF8 推挽输出，默认低电平（不响） */
void BEEP_On(void);             /* 响 */
void BEEP_Off(void);            /* 不响 */

#endif /* __BEEP_H */
