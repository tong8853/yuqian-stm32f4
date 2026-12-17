/**
  ******************************************************************************
  * @file    CAR_TRACK/src/main.c
  * @brief   Day3：小车运动 + 红外循迹（YL-86 电机驱动 + 三路红外对管）
  *
  * 硬件接线（见 GEC-M4_硬件速查.md / motor.h / track.h）：
  *   电机（YL-86，低电平有效）
  *     B-1A 左后退 -> PB7      B-2A 左前进 -> PD6
  *     A-1A 右后退 -> PA4      A-1B 右前进 -> PD7
  *   循迹（模块丝印 VCC L C R GND）
  *     L -> PB6 (P8-13)   C -> PE5 (P8-14)   R -> PE6 (P8-15)
  *
  * 红外对管电平：对着黑线 -> 没反射 -> OUT 高 1（LED 灭）
  *               对着白底 -> 有反射 -> OUT 低 0（LED 亮）
  *
  * 循迹逻辑（l/c/r = 1 表示该探头正对黑线）：
  *   0 1 0  中间压线           -> 前进
  *   1 0 0  只有左边压线       -> 左转
  *   0 0 1  只有右边压线       -> 右转
  *   1 1 0  左+中压线（偏左）  -> 左转
  *   0 1 1  中+右压线（偏右）  -> 右转
  *   1 1 1  全黑（横线/出界）  -> 停
  *   其它（全白丢线 / 1 0 1）  -> 停
  ******************************************************************************
  */

#include "main.h"
#include "motor.h"
#include "track.h"
#include "led.h"
#include "delay.h"

/* ============================ 测试模式开关 ============================
 *   CAR_MODE = 0 : 正式循迹模式（平时用的版本）
 *   CAR_MODE = 1 : 电机自检（车架空！不用循迹模块）
 *                  前进2s -> 停1s -> 后退2s -> 停1s -> 左转2s -> 停1s
 *                  -> 右转2s -> 停1s，循环，用来核对四个方向和接线
 *   CAR_MODE = 2 : 循迹探头自检（不用电机；看板载 4 颗 LED）
 *                  D1 = L, D2 = C, D3 = R：探头对着白底/手/桌面 -> 灯亮
 *                                          探头对着黑线（无反射） -> 灯灭
 *                  用来核对 L/C/R 有没有接对、电位器调得灵不灵
 * ==================================================================== */
#define CAR_MODE        0

#if CAR_MODE == 1
/* 电机自检序列：每个动作 2s，间隔停 1s */
static void car_motor_test(void)
{
    while (1)
    {
        Motor_GoUp();               Mdelay_Lib(2000);   /* 前进：两轮都朝车头方向 */
        Motor_Stop();               Mdelay_Lib(1000);

        Motor_GoBack();             Mdelay_Lib(2000);   /* 后退：两轮都朝车尾方向 */
        Motor_Stop();               Mdelay_Lib(1000);

        Motor_TurnLeft();           Mdelay_Lib(2000);   /* 左转：俯视逆时针 */
        Motor_Stop();               Mdelay_Lib(1000);

        Motor_TurnRight();          Mdelay_Lib(2000);   /* 右转：俯视顺时针 */
        Motor_Stop();               Mdelay_Lib(1000);
    }
}
#endif /* CAR_MODE == 1 */

#if CAR_MODE == 2
/* 循迹探头自检：D1/D2/D3 亮 = 该路探头收到反射（白底/有物体），灭 = 黑线/无反射 */
static void car_track_test(void)
{
    while (1)
    {
        if (Track_L()) LED_Off(LED_D1); else LED_On(LED_D1);
        if (Track_C()) LED_Off(LED_D2); else LED_On(LED_D2);
        if (Track_R()) LED_Off(LED_D3); else LED_On(LED_D3);
    }
}
#endif /* CAR_MODE == 2 */

#if CAR_MODE == 0
/* 正式循迹模式 */
static void car_track(void)
{
    uint8_t l, c, r;

    while (1)
    {
        l = Track_L();              /* 1 = 正对黑线, 0 = 白底 */
        c = Track_C();
        r = Track_R();

        if (l == 0 && c == 1 && r == 0)
        {
            /* 只有中间在黑线上 -> 直行 */
            Motor_GoUp();
        }
        else if (l == 1 && c == 0 && r == 0)
        {
            /* 黑线偏到左边 -> 左转找线 */
            Motor_TurnLeft();
        }
        else if (l == 0 && c == 0 && r == 1)
        {
            /* 黑线偏到右边 -> 右转找线 */
            Motor_TurnRight();
        }
        else if (l == 1 && c == 1 && r == 0)
        {
            /* 左+中都在黑线上，车偏右了 -> 往左修 */
            Motor_TurnLeft();
        }
        else if (l == 0 && c == 1 && r == 1)
        {
            /* 中+右都在黑线上，车偏左了 -> 往右修 */
            Motor_TurnRight();
        }
        else
        {
            /* 1 1 1 全黑（十字/横线/出界）或 全白丢线 -> 停车，安全 */
            Motor_Stop();
        }
    }
}
#endif /* CAR_MODE == 0 */

int main(void)
{
#if CAR_MODE == 0
    Motor_Init();
    Track_Init();
    car_track();
#elif CAR_MODE == 1
    Motor_Init();
    car_motor_test();
#elif CAR_MODE == 2
    Track_Init();
    LED_Init();
    car_track_test();
#else
#error "CAR_MODE 只能是 0 / 1 / 2"
#endif
}
