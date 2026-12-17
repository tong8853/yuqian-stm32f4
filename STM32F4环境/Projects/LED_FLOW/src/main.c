/**
  ******************************************************************************
  * @file    LED_FLOW/src/main.c
  * @brief   GEC-M4 (STM32F407ZET6) 四颗 LED 流水灯 —— STM32F4xx 标准外设库
  *
  * 硬件：板载 4 颗 LED，阳极经 330R 接 VDD3V3，阴极接 GPIO —— 低电平点亮
  *   LED0 -> PF9    LED1 -> PF10   LED2 -> PE13(FSMC_D10)   LED3 -> PE14(FSMC_D11)
  *
  * 流程：LED0 → LED1 → LED2 → LED3 依次点亮 250ms，然后四颗一起亮/灭两次
  *
  * 时钟：system_stm32f4xx.c 配成 168MHz（HSE 8MHz，PLL_M=8 / N=336 / P=2）
  * 延时：模板的 Mdelay_Lib()（SysTick 1ms 中断，中断服务在 delay.c）
  ******************************************************************************
  */

#include "main.h"
#include "delay.h"

#define STEP_MS     250         /* 流水每一步点亮时间(ms) */
#define FLASH_MS    400         /* 四颗一起亮/灭的时间(ms) */

/* 4 颗 LED 的引脚表，下标就是 LED 编号 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} led_t;

static const led_t LEDS[4] = {
    { GPIOF, GPIO_Pin_9  },     /* LED0 */
    { GPIOF, GPIO_Pin_10 },     /* LED1 */
    { GPIOE, GPIO_Pin_13 },     /* LED2 = FSMC_D10 */
    { GPIOE, GPIO_Pin_14 }      /* LED3 = FSMC_D11 */
};

/* 低电平点亮 */
static void led_on (const led_t *led) { GPIO_ResetBits(led->port, led->pin); }
static void led_off(const led_t *led) { GPIO_SetBits  (led->port, led->pin); }

/**
  * @brief  LED 初始化：PF9/PF10、PE13/PE14 推挽输出，上电全灭
  */
static void LED_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    uint8_t i;

    /* 1. 开 GPIOE / GPIOF 的 AHB1 时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE | RCC_AHB1Periph_GPIOF, ENABLE);

    /* 2. 推挽输出、50MHz、无上下拉 */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    for (i = 0; i < 4; i++)
    {
        GPIO_InitStructure.GPIO_Pin = LEDS[i].pin;
        GPIO_Init(LEDS[i].port, &GPIO_InitStructure);
        led_off(&LEDS[i]);                  /* 输出高电平 -> 熄灭 */
    }
}

/**
  * @brief  主函数
  */
int main(void)
{
    uint8_t i;

    LED_Init();
    Mdelay_Lib(300);                        /* 上电稳定 */

    while (1)
    {
        /* ---- 流水：LED0 → LED1 → LED2 → LED3 ---- */
        for (i = 0; i < 4; i++)
        {
            led_on(&LEDS[i]);
            Mdelay_Lib(STEP_MS);
            led_off(&LEDS[i]);
        }

        /* ---- 四颗一起亮/灭，方便一眼确认程序在跑 ---- */
        for (i = 0; i < 4; i++) { led_on(&LEDS[i]); }
        Mdelay_Lib(FLASH_MS);
        for (i = 0; i < 4; i++) { led_off(&LEDS[i]); }
        Mdelay_Lib(FLASH_MS);
    }
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
