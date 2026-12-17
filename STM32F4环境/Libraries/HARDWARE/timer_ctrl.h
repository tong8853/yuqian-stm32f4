#ifndef __TIMER_CTRL_H
#define __TIMER_CTRL_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 控制帧节拍定时器（TIM7，基本定时器，不占任何引脚）
 *
 * 用途：给循迹控制提供严格等间隔的“帧节拍”。
 *   旧工程用主循环 Mdelay_Lib(10) 轮询，节拍会被串口/其它代码拖乱；
 *   这里改成定时器中断，节拍由硬件保证，控制周期恒定。
 *
 * 参数：TIM7 挂在 APB1，定时器时钟 84MHz（42MHz x2）
 *       PSC = 84-1 -> 1MHz 计数（1us 一拍）
 *       ARR = period_ms * 1000 - 1 -> 每 period_ms 毫秒进一次中断
 *       period_ms 取值 1~65（ARR 是 16 位）
 *
 * 注意：TIM7 中断优先级设为 1（SysTick 延时是 0），运行期间不要再调
 *       Mdelay_Lib()，它会重配 SysTick 并阻塞等待。
 * --------------------------------------------------------------- */

/* 初始化 TIM7 并启动，period_ms = 控制帧周期（毫秒） */
void TimerCtrl_Init(uint16_t period_ms);

/* 注册帧回调：每到节拍在中断里调用一次（传 NULL = 不回调） */
void TimerCtrl_SetCallback(void (*cb)(void));

/* 已产生的帧数（从 Init 起累加，32 位不会溢出） */
uint32_t TimerCtrl_Tick(void);

/* 当前帧周期（毫秒） */
uint16_t TimerCtrl_PeriodMs(void);

/* 阻塞等待 ms 毫秒（按帧节拍数，不占用 SysTick；用于自检模式） */
void TimerCtrl_WaitMs(uint32_t ms);

#endif /* __TIMER_CTRL_H */
