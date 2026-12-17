#include "motor_pwm_tim.h"

/* 通道与轮子方向对应（见头文件接线表）
 *   CH1 = PC6 左前进(B-2A)   CH2 = PC7 左后退(B-1A)
 *   CH3 = PC8 右前进(A-1B)   CH4 = PC9 右后退(A-1A)
 * 极性为 Low：CCR 数值 = 该方向脚“拉低”的比例，0=不动作，1000=全速 */

static uint16_t speed_to_ccr(int16_t v)
{
    if (v < 0) v = 0;
    if (v > MOTOR_TIM_PWM_MAX) v = MOTOR_TIM_PWM_MAX;
    return (uint16_t)v;
}

/**
  * @brief  硬件 PWM 初始化：PC6~PC9 的 AF2(TIM3)，2kHz，占空比先 0（不动作）
  */
void MotorTimPwm_Init(void)
{
    GPIO_InitTypeDef g;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* ---- 1. GPIO：防止浮空误触发，保持上拉；再切复用推挽 ---- */
    GPIO_SetBits(GPIOC, GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9);

    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource8, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource9, GPIO_AF_TIM3);

    g.GPIO_Mode  = GPIO_Mode_AF;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_Init(GPIOC, &g);

    /* ---- 2. 时基：84MHz/84=1MHz 计数，/1000 = 1kHz ---- */
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler     = 84 - 1;          /* 84MHz/84 = 1MHz 计数 */
    tb.TIM_Period        = 1000 - 1;        /* 1MHz/1000 = 1kHz PWM（周期 1ms） */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &tb);

    /* ---- 3. 四通道：PWM1 + 低有效极性 + 初始 CCR=0（恒高=不动作） ---- */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_Low;
    oc.TIM_Pulse       = 0;

    TIM_OC1Init(TIM3, &oc);
    TIM_OC2Init(TIM3, &oc);
    TIM_OC3Init(TIM3, &oc);
    TIM_OC4Init(TIM3, &oc);

    /* ---- 4. CCR 预装载：新占空比在下一周期才生效，更新无毛刺 ---- */
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);

    TIM_Cmd(TIM3, ENABLE);

    MotorTimPwm_Stop();
}

void MotorTimPwm_SetLeft(int16_t speed)
{
    if (speed > 0)
    {
        TIM3->CCR2 = 0;                              /* 后退脚高 = 不动作 */
        TIM3->CCR1 = speed_to_ccr(speed);            /* 前进脚低占比 = speed */
    }
    else if (speed < 0)
    {
        TIM3->CCR1 = 0;
        TIM3->CCR2 = speed_to_ccr((int16_t)(-speed));
    }
    else
    {
        TIM3->CCR1 = 0;
        TIM3->CCR2 = 0;
    }
}

void MotorTimPwm_SetRight(int16_t speed)
{
    if (speed > 0)
    {
        TIM3->CCR4 = 0;                              /* 后退脚高 = 不动作 */
        TIM3->CCR3 = speed_to_ccr(speed);            /* 前进脚低占比 = speed */
    }
    else if (speed < 0)
    {
        TIM3->CCR3 = 0;
        TIM3->CCR4 = speed_to_ccr((int16_t)(-speed));
    }
    else
    {
        TIM3->CCR3 = 0;
        TIM3->CCR4 = 0;
    }
}

void MotorTimPwm_Stop(void)
{
    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;
    TIM3->CCR3 = 0;
    TIM3->CCR4 = 0;
}
