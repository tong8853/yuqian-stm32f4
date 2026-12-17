#include "pid.h"

static float abs_f(float v) { return (v < 0.0f) ? -v : v; }

void Pid_Init(Pid_t *pid, float kp, float ki, float kd, float out_max, float i_sep)
{
    pid->kp      = kp;
    pid->ki      = ki;
    pid->kd      = kd;
    pid->out_max = out_max;
    pid->i_sep   = i_sep;
    Pid_Reset(pid);
}

void Pid_Reset(Pid_t *pid)
{
    pid->e1  = 0.0f;
    pid->e2  = 0.0f;
    pid->out = 0.0f;
}

void Pid_SetKp(Pid_t *pid, float kp)
{
    pid->kp = kp;
}

float Pid_Calc(Pid_t *pid, float error)
{
    float du;

    /* P：偏差变化量；I：积分分离；D：偏差二阶差分（抑制摆动） */
    du = pid->kp * (error - pid->e1);

    if (abs_f(error) <= pid->i_sep)
    {
        du += pid->ki * error;
    }

    du += pid->kd * (error - 2.0f * pid->e1 + pid->e2);

    pid->e2  = pid->e1;
    pid->e1  = error;

    pid->out += du;
    if (pid->out >  pid->out_max) pid->out =  pid->out_max;
    if (pid->out < -pid->out_max) pid->out = -pid->out_max;

    return pid->out;
}
