#include "motor_pwm.h"
#include "motor.h"

static uint8_t duty_left  = 0;      /* 0~MOTOR_PWM_STEPS */
static uint8_t duty_right = 0;

void MotorPwm_Init(void)
{
    Motor_Init();                   /* 4 脚推挽输出并预置高电平（不动作） */
    duty_left  = 0;
    duty_right = 0;
}

void MotorPwm_SetDuty(uint8_t left, uint8_t right)
{
    if (left  > MOTOR_PWM_STEPS) left  = MOTOR_PWM_STEPS;
    if (right > MOTOR_PWM_STEPS) right = MOTOR_PWM_STEPS;
    duty_left  = left;
    duty_right = right;
}

void MotorPwm_Step(uint8_t phase)
{
    if (phase >= MOTOR_PWM_STEPS)
        return;

    /* 本拍还在占空比范围内 -> 前进（前进脚低、后退脚高）；
     * 否则 0 -> 两脚高（不驱动，电机滑行） */
    Motor_LeftWheel ((phase < duty_left)  ? 1 : 0);
    Motor_RightWheel((phase < duty_right) ? 1 : 0);
}
