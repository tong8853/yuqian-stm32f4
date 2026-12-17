#include "led.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} led_pin_t;

static const led_pin_t LED_PINS[LED_NUM] = {
    { GPIOF, GPIO_Pin_9  },     /* D1 */
    { GPIOF, GPIO_Pin_10 },     /* D2 */
    { GPIOE, GPIO_Pin_13 },     /* D3 */
    { GPIOE, GPIO_Pin_14 }      /* D4 */
};

void LED_Init(void)
{
    GPIO_InitTypeDef g;
    uint8_t i;

    /* GPIOE / GPIOF 时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE | RCC_AHB1Periph_GPIOF, ENABLE);

    /* 推挽输出 50MHz */
    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    for (i = 0; i < LED_NUM; i++)
    {
        g.GPIO_Pin = LED_PINS[i].pin;
        GPIO_Init(LED_PINS[i].port, &g);
        GPIO_SetBits(LED_PINS[i].port, LED_PINS[i].pin);    /* 高电平 -> 灭 */
    }
}

void LED_On(uint8_t led)
{
    if (led < LED_NUM)
        GPIO_ResetBits(LED_PINS[led].port, LED_PINS[led].pin);  /* 低电平点亮 */
}

void LED_Off(uint8_t led)
{
    if (led < LED_NUM)
        GPIO_SetBits(LED_PINS[led].port, LED_PINS[led].pin);
}

void LED_Toggle(uint8_t led)
{
    if (led < LED_NUM)
    {
        if (GPIO_ReadOutputDataBit(LED_PINS[led].port, LED_PINS[led].pin) == Bit_SET)
            GPIO_ResetBits(LED_PINS[led].port, LED_PINS[led].pin);
        else
            GPIO_SetBits(LED_PINS[led].port, LED_PINS[led].pin);
    }
}

void LED_AllOn(void)
{
    uint8_t i;
    for (i = 0; i < LED_NUM; i++)
        GPIO_ResetBits(LED_PINS[i].port, LED_PINS[i].pin);
}

void LED_AllOff(void)
{
    uint8_t i;
    for (i = 0; i < LED_NUM; i++)
        GPIO_SetBits(LED_PINS[i].port, LED_PINS[i].pin);
}
