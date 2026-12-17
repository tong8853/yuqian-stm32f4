/* ----------------------------------------------------------------------
 * LED_Blink - GEC-M4 (STM32F407ZET6) 点灯例程
 * 纯寄存器操作，不依赖 ST 标准外设库，便于命令行直接编译
 *
 * 板载 LED（阳极经 330R 接 VDD3V3，阴极接 GPIO，低电平点亮）:
 *   LED0 -> PF9   (原理图 pin 21)
 *   LED1 -> PF10  (原理图 pin 22)
 *   另外两颗复用 FSMC 数据线的 LED:
 *   LED2 -> PE13 = FSMC_D10
 *   LED3 -> PE14 = FSMC_D11
 *
 * 时钟: 复位后为内部 HSI 16MHz（本工程不配置 PLL）
 * 延时: SysTick 计数，时钟源 HCLK/8 = 2MHz
 * -------------------------------------------------------------------- */
#include <stdint.h>

#define REG32(addr)      (*(volatile uint32_t *)(addr))

/* RCC */
#define RCC_BASE         0x40023800UL
#define RCC_AHB1ENR      REG32(RCC_BASE + 0x30)

/* GPIO */
#define GPIOE_BASE       0x40021000UL
#define GPIOF_BASE       0x40021400UL

typedef struct {
    volatile uint32_t MODER;
    volatile uint32_t OTYPER;
    volatile uint32_t OSPEEDR;
    volatile uint32_t PUPDR;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t LCKR;
    volatile uint32_t AFR[2];
} GPIO_Type;

#define GPIOE            ((GPIO_Type *)GPIOE_BASE)
#define GPIOF            ((GPIO_Type *)GPIOF_BASE)

/* SysTick */
#define SYST_CSR         REG32(0xE000E010UL)
#define SYST_RVR         REG32(0xE000E014UL)
#define SYST_CVR         REG32(0xE000E018UL)

void SystemInit(void)
{
    /* 保持默认 HSI 16MHz，不使用外部晶振 */
}

static void gpio_config_output(GPIO_Type *port, uint32_t pin)
{
    /* 通用推挽输出, 中速 */
    port->MODER   &= ~(3UL << (pin * 2));
    port->MODER   |=  (1UL << (pin * 2));
    port->OTYPER  &= ~(1UL << pin);
    port->OSPEEDR &= ~(3UL << (pin * 2));
    port->OSPEEDR |=  (1UL << (pin * 2));
    port->PUPDR   &= ~(3UL << (pin * 2));
}

/* 点亮(LED 低电平有效) */
static void led_on(GPIO_Type *port, uint32_t pin)   { port->BSRR = (1UL << (pin + 16)); }
static void led_off(GPIO_Type *port, uint32_t pin)  { port->BSRR = (1UL << pin); }

static void delay_ms(uint32_t ms)
{
    /* SysTick 时钟 = HCLK/8 = 2MHz -> 1ms 需要 2000 个计数 */
    SYST_RVR = 2000UL - 1UL;
    SYST_CVR = 0;
    SYST_CSR = 5UL;                 /* ENABLE=1, CLKSOURCE=0 (HCLK/8) */
    while (ms--) {
        while ((SYST_CSR & (1UL << 16)) == 0UL) { }
    }
    SYST_CSR = 0;
}

int main(void)
{
    /* 打开 GPIOE / GPIOF 时钟 */
    RCC_AHB1ENR |= (1UL << 4) | (1UL << 5);

    gpio_config_output(GPIOF, 9);    /* LED0 */
    gpio_config_output(GPIOF, 10);   /* LED1 */
    gpio_config_output(GPIOE, 13);   /* LED2 (FSMC_D10) */
    gpio_config_output(GPIOE, 14);   /* LED3 (FSMC_D11) */

    /* 全灭 */
    led_off(GPIOF, 9);
    led_off(GPIOF, 10);
    led_off(GPIOE, 13);
    led_off(GPIOE, 14);
    delay_ms(300);

    for (;;) {
        /* 流水灯: 依次点亮 4 颗 LED */
        led_on (GPIOF, 9);  delay_ms(250); led_off(GPIOF, 9);
        led_on (GPIOF, 10); delay_ms(250); led_off(GPIOF, 10);
        led_on (GPIOE, 13); delay_ms(250); led_off(GPIOE, 13);
        led_on (GPIOE, 14); delay_ms(250); led_off(GPIOE, 14);

        /* 四颗一起闪两次，方便一眼看出程序在跑 */
        led_on (GPIOF, 9); led_on (GPIOF, 10); led_on(GPIOE, 13); led_on(GPIOE, 14);
        delay_ms(400);
        led_off(GPIOF, 9); led_off(GPIOF, 10); led_off(GPIOE, 13); led_off(GPIOE, 14);
        delay_ms(400);
    }
}
