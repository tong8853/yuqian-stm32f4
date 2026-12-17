#include "track.h"

/* 索引 0=左(L) 1=中(C) 2=右(R) */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} track_pin_t;

static const track_pin_t TRACK_PINS[3] = {
    { TRACK_L_PORT, TRACK_L_PIN },
    { TRACK_C_PORT, TRACK_C_PIN },
    { TRACK_R_PORT, TRACK_R_PIN }
};

/**
  * @brief  3 个引脚配成输入（悬空/无上下拉），模块 OUT 推挽驱动它们
  */
void Track_Init(void)
{
    GPIO_InitTypeDef g;
    uint8_t i;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOE, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_IN;
    g.GPIO_OType = GPIO_OType_PP;       /* 输入模式下无效 */
    g.GPIO_Speed = GPIO_Speed_50MHz;    /* 同上 */
    g.GPIO_PuPd  = GPIO_PuPd_NOPULL;    /* 悬空输入 */

    for (i = 0; i < 3; i++)
    {
        g.GPIO_Pin = TRACK_PINS[i].pin;
        GPIO_Init(TRACK_PINS[i].port, &g);
    }
}

static uint8_t track_read_raw(uint8_t idx)
{
    if (idx >= 3)
        return 0;
    return (GPIO_ReadInputDataBit(TRACK_PINS[idx].port, TRACK_PINS[idx].pin) == Bit_SET) ? 1 : 0;
}

uint8_t Track_L(void) { return track_read_raw(0); }
uint8_t Track_C(void) { return track_read_raw(1); }
uint8_t Track_R(void) { return track_read_raw(2); }

uint8_t Track_Read(void)
{
    return (uint8_t)((Track_L() << 2) | (Track_C() << 1) | Track_R());
}
