/**
  ******************************************************************************
  * @file    EXTI_KEY_LED/src/main.c
  * @brief   中断实现按键控灯：按下对应按键，对应 LED 状态翻转
  *
  *          外部中断 EXTI + NVIC（标准外设库）
  *
  * 硬件（见 GEC-M4_硬件速查.md）：
  *   KEY1 = PA0 -> EXTI0 -> EXTI0_IRQHandler -> 翻转 D1 (PF9)
  *   KEY2 = PE2 -> EXTI2 -> EXTI2_IRQHandler -> 翻转 D2 (PF10)
  *   KEY3 = PE3 -> EXTI3 -> EXTI3_IRQHandler -> 翻转 D3 (PE13)
  *   KEY4 = PE4 -> EXTI4 -> EXTI4_IRQHandler -> 翻转 D4 (PE14)
  *   按键上拉输入：空闲高，按下变低 -> 下降沿触发
  ******************************************************************************
  */

#include "main.h"
#include "led.h"
#include "key.h"
#include "delay.h"

/* 中断里用的公共处理：清标志 -> 消抖 -> 确认仍按下 -> 翻转灯 */
static void EXTI_Key_Handler(uint32_t line, uint8_t key, uint8_t led);

/**
  * @brief  外部中断初始化：4 个按键各占一条 EXTI 线
  */
void EXTIn_Init(void)
{
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* EXTI 引脚映射要经过 SYSCFG，先开 SYSCFG 时钟（APB2） */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    /* ================= 1、中断源 配置 ================= */

    /* 引脚 -> EXTI 线：引脚号 n 只能接 EXTI 线 n
     *   PA0 -> EXTI0    PE2 -> EXTI2    PE3 -> EXTI3    PE4 -> EXTI4      */
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOA, EXTI_PinSource0);   /* KEY1 */
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOE, EXTI_PinSource2);   /* KEY2 */
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOE, EXTI_PinSource3);   /* KEY3 */
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOE, EXTI_PinSource4);   /* KEY4 */

    EXTI_InitStructure.EXTI_Line    = EXTI_Line0 | EXTI_Line2 | EXTI_Line3 | EXTI_Line4;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;        /* 产生中断（不是事件） */
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;       /* 上拉空闲高，按下变低 -> 下降沿 */
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    /* ================= 2、NVIC 配置 ================= */

    /* 抢占优先级 2、响应优先级 2（分组 NVIC_PriorityGroup_2 已在 main 里设） */
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;

    NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;  NVIC_Init(&NVIC_InitStructure);   /* KEY1 */
    NVIC_InitStructure.NVIC_IRQChannel = EXTI2_IRQn;  NVIC_Init(&NVIC_InitStructure);   /* KEY2 */
    NVIC_InitStructure.NVIC_IRQChannel = EXTI3_IRQn;  NVIC_Init(&NVIC_InitStructure);   /* KEY3 */
    NVIC_InitStructure.NVIC_IRQChannel = EXTI4_IRQn;  NVIC_Init(&NVIC_InitStructure);   /* KEY4 */
}

/**
  * @brief  按键中断公共处理
  * @param  line : EXTI 线（EXTI_Line0/2/3/4）
  * @param  key  : 按键编号（KEY1~KEY4）
  * @param  led  : 灯编号（LED_D1~LED_D4）
  */
static void EXTI_Key_Handler(uint32_t line, uint8_t key, uint8_t led)
{
    if (EXTI_GetITStatus(line) == RESET)
        return;                         /* 不是这条线触发的，直接退出 */

    EXTI_ClearITPendingBit(line);       /* 清挂起位，否则退出中断后会再次进入 */

    /* 机械按键按下会抖动几下，这里等 20ms 再确认一次仍处于按下状态；
     * 这段时间新置起来的挂起位在最后统一清掉 */
    Mdelay_Lib(20);

    if (KEY_IsPressed(key))             /* 确实按着 -> 有效按键 */
        LED_Toggle(led);                /* 灯状态翻转：亮<->灭 */

    EXTI_ClearITPendingBit(line);       /* 清掉抖动期间可能再次置起的挂起位 */
}

/* ============ 中断服务函数（名字必须与启动文件向量表一致） ============ */

void EXTI0_IRQHandler(void)             /* KEY1 -> D1 */
{
    EXTI_Key_Handler(EXTI_Line0, KEY1, LED_D1);
}

void EXTI2_IRQHandler(void)             /* KEY2 -> D2 */
{
    EXTI_Key_Handler(EXTI_Line2, KEY2, LED_D2);
}

void EXTI3_IRQHandler(void)             /* KEY3 -> D3 */
{
    EXTI_Key_Handler(EXTI_Line3, KEY3, LED_D3);
}

void EXTI4_IRQHandler(void)             /* KEY4 -> D4 */
{
    EXTI_Key_Handler(EXTI_Line4, KEY4, LED_D4);
}

/**
  * @brief  主函数
  */
int main(void)
{
    /* ================= 1、相关初始化 ================= */

    /* 优先级分组放这里：2 位抢占优先级 + 2 位响应优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    LED_Init();                         /* LED 推挽输出，上电全灭 */
    KEY_Init();                         /* 4 个按键，上拉输入 */
    EXTIn_Init();                       /* EXTI 中断源 + NVIC */

    /* ================= 2、主循环空转 ================= */
    /* 按键和翻转都在中断里完成，main 什么都不用轮询 */
    while (1)
    {
        ;
    }
}
