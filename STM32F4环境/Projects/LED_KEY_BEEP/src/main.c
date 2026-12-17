/**
  ******************************************************************************
  * @file    LED_KEY_BEEP/src/main.c
  * @brief   GEC-M4 (STM32F407ZET6) 练习：按键控灯 + 多键按下蜂鸣器响
  *
  * 功能（模块化：LED / KEY / BEEP 各自一对 .c/.h）：
  *   - 按下 KEY1(D1亮)、KEY2(D2亮)、KEY3(D3亮)、KEY4(D4亮)，松开对应灯灭
  *   - 同时按下 2 个及以上按键 -> 蜂鸣器响；否则不响
  *
  * 硬件（原理图 02-KEY_LED 页）：
  *   D1~D4  : PF9 / PF10 / PE13 / PE14    低电平点亮
  *   KEY1~4 : PA0 / PE2 / PE3 / PE4       上拉输入，按下为低
  *   BEEP   : PF8                         推挽输出，高电平响
  ******************************************************************************
  */

#include "main.h"
#include "led.h"
#include "key.h"
#include "beep.h"

// 蜂鸣器响（按键阈值）
#define BEEP_KEY_THRESHOLD      2

int main(void)
{
    uint8_t mask;       // KEY_Scan() 的结果，bit0~3 = KEY1~KEY4 
    uint8_t count;      // 当前按下的按键个数 
    uint8_t i;

    LED_Init();
    KEY_Init();
    BEEP_Init();

    while (1)
    {
        mask  = KEY_Scan();
        count = 0;

        for (i = 0; i < KEY_NUM; i++)
        {
            if (mask & (1u << i))
            {
                LED_On(i);          // 按下：对应 LED 亮 
                count++;
            }
            else
            {
                LED_Off(i);         // 松开：对应 LED 灭
            }
        }

        if (count >= BEEP_KEY_THRESHOLD)
            BEEP_On();
        else
            BEEP_Off();
    }
}
