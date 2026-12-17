/**
  ******************************************************************************
  * @file    LED_Blink_SPL/src/main.c
  * @brief   GEC-M4 (STM32F407ZET6) 点灯例程 —— STM32F4xx 标准外设库版本
  *
  * 两种用法，只改下面配置区的宏，逻辑不用动：
  *   LED_MODE_SINGLE : 只点一颗（默认），再用 SINGLE_STEADY 选常亮还是闪烁
  *   LED_MODE_FLOW   : 4 颗流水灯
  *
  * 板载 4 颗 LED：阳极经 330R 接 VDD3V3，阴极接 GPIO —— 低电平点亮
  *   LED0 -> PF9    LED1 -> PF10   LED2 -> PE13(FSMC_D10)   LED3 -> PE14(FSMC_D11)
  *
  * 时钟：system_stm32f4xx.c 配成 168MHz（HSE 8MHz，PLL_M=8 / N=336 / P=2）
  * 延时：模板的 Mdelay_Lib()（SysTick 1ms 中断，中断服务在 delay.c）
  ******************************************************************************
  */

#include "main.h"
#include "delay.h"

/* ============================ 配置区 ============================ */

#define LED_MODE_SINGLE     0           /* 只点一颗 */
#define LED_MODE_FLOW       1           /* 4 颗流水 */

#define LED_MODE            LED_MODE_SINGLE     /* <-- 想跑流水灯就改成 LED_MODE_FLOW */

/* 只点一颗时点哪颗：0=LED0(PF9) 1=LED1(PF10) 2=LED2(PE13) 3=LED3(PE14) */
#define SINGLE_LED_INDEX    1

/* 只点一颗时：1=一直常亮   0=每 FLASH_MS 毫秒翻转一次（闪烁） */
#define SINGLE_STEADY       1

#define FLASH_MS            500         /* 闪烁半周期(ms) */
#define STEP_MS             250         /* 流水每一步(ms) */

/* ================================================================ */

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
  * @brief  PF9/PF10/PE13/PE14 全部配成推挽输出，并输出高电平（熄灭）
  * @note   只想点一颗时严格来说只配那一颗的引脚也行；这里统一配好，
  *         顺便保证另外三颗不会因为引脚悬空而乱闪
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
        led_off(&LEDS[i]);                  /* 上电先全灭 */
    }
}

#if LED_MODE == LED_MODE_SINGLE
/**
  * @brief  只点一颗
  */
static void Run_Single(void)
{
    const led_t *led = &LEDS[SINGLE_LED_INDEX];

    led_on(led);                            /* 拉低 -> 点亮 */

#if SINGLE_STEADY
    while (1)
    {
        //常亮
    }
#else
    while (1)
    {
        Mdelay_Lib(FLASH_MS);
        led_off(led);
        Mdelay_Lib(FLASH_MS);
        led_on(led);
    }
#endif
}

#endif

#if LED_MODE == LED_MODE_FLOW
/**
  * @brief  4 颗流水
  */
static void Run_Flow(void)
{
    uint8_t i;

    while (1)
    {
        for (i = 0; i < 4; i++)
        {
            led_on(&LEDS[i]);
            Mdelay_Lib(STEP_MS);
            led_off(&LEDS[i]);
        }

        /* 四颗一起亮灭一次，便于确认程序在跑 */
        for (i = 0; i < 4; i++) { led_on(&LEDS[i]); }
        Mdelay_Lib(FLASH_MS);
        for (i = 0; i < 4; i++) { led_off(&LEDS[i]); }
        Mdelay_Lib(FLASH_MS);
    }
}
#endif

/**
  * @brief  主函数
  */
int main(void)
{
    LED_Init();

    Mdelay_Lib(300);                        /* 上电稳定 */

#if   LED_MODE == LED_MODE_SINGLE
    Run_Single();
#elif LED_MODE == LED_MODE_FLOW
    Run_Flow();
#else
#error "LED_MODE 配置不正确"
#endif
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
