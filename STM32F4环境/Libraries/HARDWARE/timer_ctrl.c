#include "timer_ctrl.h"

/* TIM7 定时器时钟：APB1 分频 != 1 时定时器时钟 x2 -> 84MHz */
#define TIM7_PSC             (84 - 1)      /* 84MHz/84 = 1MHz，1us 一拍 */

static volatile uint32_t s_tick      = 0;
static uint16_t          s_period_ms = 0;
static void            (*s_callback)(void) = 0;

/**
  * @brief  TIM7 周期中断初始化（基本定时器，只做时基，不占 GPIO）
  */
void TimerCtrl_Init(uint16_t period_ms)
{
    TIM_TimeBaseInitTypeDef tb;
    NVIC_InitTypeDef        nv;

    if (period_ms == 0)  period_ms = 1;
    if (period_ms > 65)  period_ms = 65;        /* ARR 16 位上限 */
    s_period_ms = period_ms;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler     = TIM7_PSC;
    tb.TIM_Period        = (uint32_t)period_ms * 1000u - 1u;   /* 1MHz 计数 -> period_ms 毫秒 */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM7, &tb);

    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    /* 优先级分组 2（2 位抢占 + 2 位子优先级）；TIM7 抢占优先级 1，
     * 低于 SysTick(0)，保证延时仍可用，但控制帧节拍不会被它拖乱 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nv.NVIC_IRQChannel                   = TIM7_IRQn;
    nv.NVIC_IRQChannelPreemptionPriority = 1;
    nv.NVIC_IRQChannelSubPriority        = 1;
    nv.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nv);

    TIM_Cmd(TIM7, ENABLE);
}

void TimerCtrl_SetCallback(void (*cb)(void))
{
    s_callback = cb;
}

uint32_t TimerCtrl_Tick(void)
{
    return s_tick;
}

uint16_t TimerCtrl_PeriodMs(void)
{
    return s_period_ms;
}

void TimerCtrl_WaitMs(uint32_t ms)
{
    uint32_t need = (ms + s_period_ms - 1u) / s_period_ms;   /* 换算成帧数，向上取整 */
    uint32_t start = s_tick;
    if (need == 0) need = 1;
    while ((uint32_t)(s_tick - start) < need)
    {
        /* 空等节拍；自检模式下没有注册回调，不会影响电机 */
    }
}

/**
  * @brief  TIM7 中断：帧计数 + 回调（启动文件里是弱定义，这里覆盖）
  */
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
        s_tick++;
        if (s_callback != 0)
        {
            s_callback();
        }
    }
}
