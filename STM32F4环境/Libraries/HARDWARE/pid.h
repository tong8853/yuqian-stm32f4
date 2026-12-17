#ifndef __PID_H
#define __PID_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 增量式 PID 控制器（输出增量，天然抗积分饱和、模式切换无冲击）
 *
 *   Δu(k) = Kp·[e(k)-e(k-1)] + Ki·e(k) + Kd·[e(k)-2e(k-1)+e(k-2)]
 *   u(k)  = u(k-1) + Δu(k)，再限幅到 ±out_max
 *
 * 对循迹小车的两点工程化处理：
 *   ① 积分分离：|e| > i_sep 时不积分。循迹是动态跟踪，误差方向不断
 *      翻转，连续弯道里积分项会累积出额外转向量导致过冲/画龙，
 *      只有"压着线小幅稳态偏差"时积分才有意义（消除左右轮差异）。
 *   ② 输出限幅：u 是左右轮差速调整量，限幅后内侧轮不会被打到反转。
 * --------------------------------------------------------------- */

typedef struct {
    float kp, ki, kd;
    float e1, e2;          /* e(k-1)、e(k-2) */
    float out;             /* 当前累计输出 u(k) */
    float out_max;         /* 输出限幅（正负对称） */
    float i_sep;           /* 积分分离阈值：|e| <= i_sep 才积分 */
} Pid_t;

void  Pid_Init(Pid_t *pid, float kp, float ki, float kd, float out_max, float i_sep);
void  Pid_Reset(Pid_t *pid);                 /* 清零历史与输出（状态机切换时用） */
float Pid_Calc(Pid_t *pid, float error);     /* 增量式计算，返回限幅后的 u(k) */
void  Pid_SetKp(Pid_t *pid, float kp);       /* 软着陆期间临时改 Kp */

#endif /* __PID_H */
