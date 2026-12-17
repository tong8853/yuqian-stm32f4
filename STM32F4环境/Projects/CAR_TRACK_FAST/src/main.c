/**
  ******************************************************************************
  * @file    CAR_TRACK_FAST/src/main.c
  * @brief   高效循迹：3 路红外不变，升级"控制"——
  *          10ms 控制帧 + 软件 PWM 差速 + 比例转向 + 丢线短暂记忆
  *
  * 和 CAR_TRACK（开关式：直行全速 / 原地反转）的区别：
  *   1) 速度可调：MotorPwm 把每轮分成 0~10 档（10ms 周期，1ms 一拍）
  *   2) 比例转向：偏差越大，左右轮占空比差越大；内侧轮只减速不反转 -> 不甩头、不画龙
  *   3) 固定约 100Hz 的控制帧：每 10ms 采一次线，算一次占空比
  *   4) 丢线保持：全白时沿用最后一次的修正方向继续找线（最多 200ms），找不到再停
  *
  * 接线（速查表 2.5/2.6）：
  *   循迹 L=PB6 (P8-13)   C=PE5 (P8-14)   R=PE6 (P8-15)   （1=黑线, 0=白底）
  *   电机 B-1A/PB7 左后退  B-2A/PD6 左前进  A-1A/PA4 右后退  A-1B/PD7 右前进（低电平有效）
  ******************************************************************************
  */

#include "main.h"
#include "motor_pwm.h"
#include "track.h"
#include "delay.h"

/* ============================ 可调参数 ============================ */
#define BASE_DUTY           8       /* 直行占空比 8/10 = 80%（6~9，越小越稳越慢） */
#define KP_DUTY             3       /* 比例系数：e2 每变 1，左右各让出 3 档（共差 6 档 = 60%） */
#define LOST_HOLD_FRAMES    20      /* 全白丢线时最多保持上次修正 20 帧 × 10ms = 200ms；0 = 丢线即停 */
/* ================================================================== */

#define E2_LOST             99      /* 无效 / 丢线的哨兵值 */

/*
 * 误差 e2 = 2*e，线偏右为正（l/c/r = 1 表示该探头正对黑线）：
 *
 *    l c r | e2 | 含义
 *    0 1 0 |  0 | 正压中间        -> 直行
 *    0 1 1 | +1 | 中+右压线       -> 轻微右修
 *    0 0 1 | +2 | 只有右边压线     -> 大幅右修
 *    1 1 0 | -1 | 左+中压线       -> 轻微左修
 *    1 0 0 | -2 | 只有左边压线     -> 大幅左修
 *    其它（111 横线 / 101 两侧 / 000 另处理） -> E2_LOST
 */
static int8_t line_error(uint8_t l, uint8_t c, uint8_t r)
{
    if (!l &&  c && !r) return  0;
    if (!l &&  c &&  r) return  1;
    if (!l && !c &&  r) return  2;
    if ( l &&  c && !r) return -1;
    if ( l && !c && !r) return -2;
    return E2_LOST;
}

int main(void)
{
    uint8_t l, c, r;
    uint8_t phase;
    int8_t  e2;
    int8_t  last_e2  = 0;                       /* 最后一次有效的偏差方向 */
    uint8_t lost_cnt = LOST_HOLD_FRAMES;        /* 初始视为"丢线已超时" -> 上电先停 */
    int16_t left, right;

    MotorPwm_Init();
    Track_Init();

    while (1)
    {
        /* ============ 一、每 10ms 采一次线、算一次占空比 ============ */
        l = Track_L();
        c = Track_C();
        r = Track_R();

        if (!l && !c && !r)
        {
            /* 全白：丢线。刚丢线时沿用上次的修正方向继续找一下 */
            if (lost_cnt < LOST_HOLD_FRAMES)
            {
                lost_cnt++;
                e2 = last_e2;
            }
            else
            {
                e2 = E2_LOST;                   /* 找太久还没找到 -> 停 */
            }
        }
        else
        {
            e2 = line_error(l, c, r);
            if (e2 != E2_LOST)
            {
                last_e2  = e2;                  /* 记录本次有效偏差 */
                lost_cnt = 0;
            }
            else
            {
                lost_cnt = LOST_HOLD_FRAMES;    /* 111 横线 / 101 两侧压线 -> 直接停 */
            }
        }

        if (e2 == E2_LOST)
        {
            MotorPwm_SetDuty(0, 0);             /* 两轮滑行停 */
        }
        else
        {
            /* 比例控制：偏差越大，外侧轮越快、内侧轮越慢（只减速，不反转） */
            left  = (int16_t)BASE_DUTY + (int16_t)KP_DUTY * e2;   /* 线偏右(e2>0) -> 左轮加快 */
            right = (int16_t)BASE_DUTY - (int16_t)KP_DUTY * e2;   /*                右轮减慢 */

            if (left  < 0) left  = 0; else if (left  > MOTOR_PWM_STEPS) left  = MOTOR_PWM_STEPS;
            if (right < 0) right = 0; else if (right > MOTOR_PWM_STEPS) right = MOTOR_PWM_STEPS;

            MotorPwm_SetDuty((uint8_t)left, (uint8_t)right);
        }

        /* ============ 二、输出这一帧 10ms 的软件 PWM ============ */
        for (phase = 0; phase < MOTOR_PWM_STEPS; phase++)
        {
            MotorPwm_Step(phase);               /* 第 phase 拍：驱动 或 滑行 */
            Mdelay_Lib(1);                      /* 1ms 节拍 */
        }
    }
}
