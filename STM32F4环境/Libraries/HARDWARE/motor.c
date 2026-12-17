#include "motor.h"
#include "delay.h"          /* Mdelay_Lib() */

/**
  * @brief  设置一个轮子的方向（输入低电平有效）
  * @param  fwd_port/fwd_pin : 该轮前进控制脚（接 GND 时前转）
  * @param  bwd_port/bwd_pin : 该轮后退控制脚（接 GND 时后转）
  * @param  dir : +1 前进, -1 后退, 0 停止
  */
static void motor_wheel(GPIO_TypeDef *fwd_port, uint16_t fwd_pin,
                        GPIO_TypeDef *bwd_port, uint16_t bwd_pin,
                        int8_t dir)
{
    if (dir > 0)                        /* 前进脚拉低，后退脚拉高 */
    {
        GPIO_ResetBits(fwd_port, fwd_pin);
        GPIO_SetBits  (bwd_port, bwd_pin);
    }
    else if (dir < 0)                   /* 后退脚拉低，前进脚拉高 */
    {
        GPIO_SetBits  (fwd_port, fwd_pin);
        GPIO_ResetBits(bwd_port, bwd_pin);
    }
    else                                /* 两脚都高 -> 都不动作 -> 停 */
    {
        GPIO_SetBits(fwd_port, fwd_pin);
        GPIO_SetBits(bwd_port, bwd_pin);
    }
}

/**
  * @brief  Motor 初始化：PB7 / PD6 / PA4 / PD7 推挽输出，上电先停
  * @note   防上电误转：STM32 复位后引脚是浮空输入、ODR=0，而 YL-86 是低电平有效，
  *         浮空/低电平都会被当成"前进"。所以这里先把 4 个脚的输出寄存器预置成 1，
  *         再切成推挽输出，切过去瞬间就是高电平（不动作），不会出现低电平毛刺。
  */
void Motor_Init(void)
{
    GPIO_InitTypeDef g;

    /* 三个端口时钟：GPIOA(PA4)、GPIOB(PB7)、GPIOD(PD6/PD7) */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA |
                           RCC_AHB1Periph_GPIOB |
                           RCC_AHB1Periph_GPIOD, ENABLE);

    /* 先写 ODR=1（此时还是输入模式，写 ODR 也生效），再配成输出 */
    GPIO_SetBits(MOTOR_LEFT_FWD_PORT,  MOTOR_LEFT_FWD_PIN);
    GPIO_SetBits(MOTOR_LEFT_BWD_PORT,  MOTOR_LEFT_BWD_PIN);
    GPIO_SetBits(MOTOR_RIGHT_FWD_PORT, MOTOR_RIGHT_FWD_PIN);
    GPIO_SetBits(MOTOR_RIGHT_BWD_PORT, MOTOR_RIGHT_BWD_PIN);

    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_PuPd  = GPIO_PuPd_NOPULL;

    g.GPIO_Pin = MOTOR_LEFT_FWD_PIN;  GPIO_Init(MOTOR_LEFT_FWD_PORT,  &g);
    g.GPIO_Pin = MOTOR_LEFT_BWD_PIN;  GPIO_Init(MOTOR_LEFT_BWD_PORT,  &g);
    g.GPIO_Pin = MOTOR_RIGHT_FWD_PIN; GPIO_Init(MOTOR_RIGHT_FWD_PORT, &g);
    g.GPIO_Pin = MOTOR_RIGHT_BWD_PIN; GPIO_Init(MOTOR_RIGHT_BWD_PORT, &g);

    Motor_Stop();
}

void Motor_Stop(void)
{
    motor_wheel(MOTOR_LEFT_FWD_PORT,  MOTOR_LEFT_FWD_PIN,
                MOTOR_LEFT_BWD_PORT,  MOTOR_LEFT_BWD_PIN,  0);
    motor_wheel(MOTOR_RIGHT_FWD_PORT, MOTOR_RIGHT_FWD_PIN,
                MOTOR_RIGHT_BWD_PORT, MOTOR_RIGHT_BWD_PIN, 0);
}

/**
  * @brief  单轮直接控制
  * @param  dir : +1 前进, -1 后退, 0 停止
  */
void Motor_LeftWheel(int8_t dir)
{
    motor_wheel(MOTOR_LEFT_FWD_PORT,  MOTOR_LEFT_FWD_PIN,
                MOTOR_LEFT_BWD_PORT,  MOTOR_LEFT_BWD_PIN,  dir);
}

void Motor_RightWheel(int8_t dir)
{
    motor_wheel(MOTOR_RIGHT_FWD_PORT, MOTOR_RIGHT_FWD_PIN,
                MOTOR_RIGHT_BWD_PORT, MOTOR_RIGHT_BWD_PIN, dir);
}

void Motor_GoUp(void)
{
    motor_wheel(MOTOR_LEFT_FWD_PORT,  MOTOR_LEFT_FWD_PIN,
                MOTOR_LEFT_BWD_PORT,  MOTOR_LEFT_BWD_PIN,  1);  /* 左轮前进 */
    motor_wheel(MOTOR_RIGHT_FWD_PORT, MOTOR_RIGHT_FWD_PIN,
                MOTOR_RIGHT_BWD_PORT, MOTOR_RIGHT_BWD_PIN, 1);  /* 右轮前进 */
}

void Motor_GoBack(void)
{
    motor_wheel(MOTOR_LEFT_FWD_PORT,  MOTOR_LEFT_FWD_PIN,
                MOTOR_LEFT_BWD_PORT,  MOTOR_LEFT_BWD_PIN,  -1); /* 左轮后退 */
    motor_wheel(MOTOR_RIGHT_FWD_PORT, MOTOR_RIGHT_FWD_PIN,
                MOTOR_RIGHT_BWD_PORT, MOTOR_RIGHT_BWD_PIN, -1); /* 右轮后退 */
}

void Motor_TurnLeft(void)
{
    /* 左轮后退 + 右轮前进 -> 两轮差速，原地左转 */
    motor_wheel(MOTOR_LEFT_FWD_PORT,  MOTOR_LEFT_FWD_PIN,
                MOTOR_LEFT_BWD_PORT,  MOTOR_LEFT_BWD_PIN,  -1);
    motor_wheel(MOTOR_RIGHT_FWD_PORT, MOTOR_RIGHT_FWD_PIN,
                MOTOR_RIGHT_BWD_PORT, MOTOR_RIGHT_BWD_PIN, 1);
}

void Motor_TurnRight(void)
{
    /* 左轮前进 + 右轮后退 -> 原地右转 */
    motor_wheel(MOTOR_LEFT_FWD_PORT,  MOTOR_LEFT_FWD_PIN,
                MOTOR_LEFT_BWD_PORT,  MOTOR_LEFT_BWD_PIN,  1);
    motor_wheel(MOTOR_RIGHT_FWD_PORT, MOTOR_RIGHT_FWD_PIN,
                MOTOR_RIGHT_BWD_PORT, MOTOR_RIGHT_BWD_PIN, -1);
}

void Motor_GoUp_v2(void)
{
    /* 右轮全速前进 */
    motor_wheel(MOTOR_RIGHT_FWD_PORT, MOTOR_RIGHT_FWD_PIN,
                MOTOR_RIGHT_BWD_PORT, MOTOR_RIGHT_BWD_PIN, 1);

    /* 左轮差速前进：前进脚拉低(转) 8ms；然后两个脚都拉高(停) 2ms
     * 占空比 = 8 / (8+2) = 80%，等效电压 = 80% * 最大电压 */
    GPIO_ResetBits(MOTOR_LEFT_FWD_PORT, MOTOR_LEFT_FWD_PIN);
    GPIO_SetBits  (MOTOR_LEFT_BWD_PORT, MOTOR_LEFT_BWD_PIN);
    Mdelay_Lib(8);                              /* 8ms 前进 */

    GPIO_SetBits  (MOTOR_LEFT_FWD_PORT, MOTOR_LEFT_FWD_PIN);   /* 前进脚拉高 -> 停 */
    Mdelay_Lib(2);                              /* 2ms 停 */
}
