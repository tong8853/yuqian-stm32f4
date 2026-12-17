#include "beep.h"

void BEEP_Init(void)
{
    GPIO_InitTypeDef g;

    /* GPIOF 时钟（PF8） */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);

    /* 推挽输出 */
    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    g.GPIO_Pin   = GPIO_Pin_8;
    GPIO_Init(GPIOF, &g);

    BEEP_Off();                 /* 上电默认不响 */
}

void BEEP_On(void)
{
    GPIO_SetBits(GPIOF, GPIO_Pin_8);        /* 高电平 -> S8050 导通 -> 响 */
}

void BEEP_Off(void)
{
    GPIO_ResetBits(GPIOF, GPIO_Pin_8);      /* 低电平 -> 截止 -> 不响 */
}
