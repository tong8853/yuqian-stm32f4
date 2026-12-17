#include "key.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} key_pin_t;

static const key_pin_t KEY_PINS[KEY_NUM] = {
    { GPIOA, GPIO_Pin_0 },      /* KEY1 (S1) = 网标 KEY0 */
    { GPIOE, GPIO_Pin_2 },      /* KEY2 (S2) = 网标 KEY1 */
    { GPIOE, GPIO_Pin_3 },      /* KEY3 (S3) = 网标 KEY2 */
    { GPIOE, GPIO_Pin_4 }       /* KEY4 (S4) = 网标 KEY3 */
};

void KEY_Init(void)
{
    GPIO_InitTypeDef g;
    uint8_t i;

    /* GPIOA / GPIOE 时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOE, ENABLE);

    /* 上拉输入：空闲为高，按下被拉到 GND */
    g.GPIO_Mode  = GPIO_Mode_IN;
    g.GPIO_OType = GPIO_OType_PP;       /* 输入模式下此项无效，给个默认值 */
    g.GPIO_Speed = GPIO_Speed_50MHz;    /* 同上，输入模式不用 */
    g.GPIO_PuPd  = GPIO_PuPd_UP;        /* 上拉！ */

    for (i = 0; i < KEY_NUM; i++)
    {
        g.GPIO_Pin = KEY_PINS[i].pin;
        GPIO_Init(KEY_PINS[i].port, &g);
    }
}

uint8_t KEY_IsPressed(uint8_t key)
{
    if (key >= KEY_NUM)
        return 0;

    /* 按下 = 低电平 */
    return (GPIO_ReadInputDataBit(KEY_PINS[key].port, KEY_PINS[key].pin) == Bit_RESET) ? 1 : 0;
}

uint8_t KEY_Scan(void)
{
    uint8_t i;
    uint8_t mask = 0;

    for (i = 0; i < KEY_NUM; i++)
    {
        if (KEY_IsPressed(i))
            mask |= (uint8_t)(1u << i);
    }
    return mask;
}
