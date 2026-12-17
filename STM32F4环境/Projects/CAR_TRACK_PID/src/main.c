/**
  ******************************************************************************
  * @file    CAR_TRACK_PID/src/main.c
  * @brief   循迹小车（定时器版）：虚拟传感器 + 增量式 PID + 状态机
  *
  * 相比 CAR_TRACK_PWM 的改动（借鉴"虚拟传感器 / 状态机预测 / 增量式PID"）：
  *   1) 虚拟传感器（line_sensor.c）
  *      · 3 帧多数表决滤波，去掉数字量抖动
  *      · 加权平均虚拟中心偏差 e = Σ(w_i·b_i)/Σb_i，压线路数被归一化
  *      · 状态机 + 历史记忆：000（缝隙盲区/丢线）时用"上次偏差 + 趋势"
  *        外推虚拟偏差继续控车，不再停车或无方向蛇行
  *   2) 控制律：纯比例 -> 增量式 PID（Kp/Ki/Kd），带积分分离与输出限幅
  *   3) 速度规划：弯道按 |e| 降速 + 左右轮输出斜坡限制
  *   4) 节拍：主循环 Mdelay_Lib 轮询 -> TIM7 定时器中断，帧周期恒定 5ms
  *   5) 电机：仍用 TIM3 四通道硬件 PWM（1kHz，0.1% 分辨率）
  *
  * ★ 接线（与 CAR_TRACK_PWM 相同）★
  *   电机 YL-86（低电平有效）-> P8 Camera 排针 8~11 脚：
  *     P8-8  PC6 (TIM3_CH1) -> B-2A  左轮前进
  *     P8-9  PC7 (TIM3_CH2) -> B-1A  左轮后退
  *     P8-10 PC8 (TIM3_CH3) -> A-1B  右轮前进
  *     P8-11 PC9 (TIM3_CH4) -> A-1A  右轮后退
  *   循迹：L->PB6(P8-13)  C->PE5(P8-14)  R->PE6(P8-15)（1=黑线, 0=白底）
  *
  * 状态机：
  *   ST_TRACK  正常循迹（含 000 盲区的虚拟预测期），PID + 弯道降速
  *   ST_CROSS  111 全黑（横线/宽线）：直行冲过去，超时判终点停车
  *   ST_SEARCH 持续 000 超过窗口：原地旋转找线，单向超时自动反向
  *   ST_STOP   找不到线 / 终点横线超时：停机
  ******************************************************************************
  */

#include "main.h"
#include "stm32f4xx.h"
#include "motor_pwm_tim.h"
#include "track.h"
#include "line_sensor.h"
#include "pid.h"
#include "timer_ctrl.h"
#include "led.h"

/* ============================ 测试模式开关 ============================
 *   0 : 正式循迹
 *   1 : 电机方向自检 —— 前进 2s → 停 1s → 后退 2s → 停 1s 循环（★车要架空★）
 *   2 : 探头自检 —— 板载 D1/D2/D3 = L/C/R，亮=白底，灭=黑线（与模块灯一致）
 * ==================================================================== */
#define CAR_TEST_MODE       0

/* ============================ 可调参数 ============================ */
/* ---- 节拍 ---- */
#define FRAME_MS            5       /* 控制帧周期 5ms = 200Hz */

/* ---- 直行基准（千分比）----
 * 实测左轮 90%、右轮 100% 才跑得直；换电池/换地面后按 3 米直道偏差重调 */
#define BASE_LEFT_SPEED     900
#define BASE_RIGHT_SPEED    1000

/* ---- 增量式 PID（偏差量程 ±1000，输出量程 ±PID_OUT_MAX 千分比）---- */
#define PID_KP              0.60f   /* 偏差 1000 -> 约 600 的差速 */
#define PID_KI              0.0005f /* 积分分离，只在小偏差时生效 */
#define PID_KD              0.30f   /* 压直道摆动；抖动大就调小 */
#define PID_OUT_MAX         900     /* 差速调整上限：内侧轮最多减到 0，不反转 */
#define PID_I_SEP           200     /* |e| <= 200 才积分 */

/* ---- 速度规划 ---- */
#define SLOW_AMOUNT         300     /* |e|=1000 时基础速度降 30% */
#define RAMP_STEP           60      /* 每帧(5ms)轮速最多变 60，120ms 走完满幅 */

/* ---- 000 缝隙盲区 ---- */
#define GAP_MAX_FRAMES      60      /* 连续 000 超过 60 帧(300ms) 才升级为旋转搜索 */
#define GAP_SPEED_SCALE     0.6f    /* 盲区期间基础速度降到 60% */
#define GAP_BIAS            200     /* 有方向信息时：朝线所在侧的定向偏置 */
#define GAP_DITHER_AMP      250     /* 无方向信息时：左右微摆幅度（让探头横向扫过黑线） */
#define GAP_DITHER_FRAMES   12      /* 微摆每 12 帧(60ms) 换一次方向 */

/* ---- 111 全黑（横线）---- */
#define CROSS_SPEED_LEFT    700
#define CROSS_SPEED_RIGHT   780
#define CROSS_MAX_FRAMES    400     /* 全黑持续 2s 判为终点横线 -> 停车 */

/* ---- 丢线旋转搜索 ---- */
#define SEARCH_SPEED        700     /* 原地旋转轮速 */
#define SEARCH_TURN_FRAMES  120     /* 单向转 120 帧(600ms) 没找到就反向 */
#define SEARCH_MAX_FRAMES   1200    /* 总共找 6s 还没找到 -> 停车 */

/* ---- 捕获软着陆 ---- */
#define CAPTURE_HOLD_FRAMES 30      /* 压回线后 30 帧(150ms) 内 Kp 减半 + 限速 */
#define CAPTURE_MAX_SPEED   800
#define CAPTURE_KP_SCALE    0.5f

/* ---- 调试指示 ---- */
#define LED_DEBUG           1       /* 1=D1/D2/D3 显示 L/C/R，D4 亮=正在搜索 */
/* ================================================================== */

/* ------------------------------ 状态机 ------------------------------ */
#define ST_TRACK            0
#define ST_CROSS            1
#define ST_SEARCH           2
#define ST_STOP             3

static Pid_t    s_pid;
static uint8_t  s_state          = ST_TRACK;
static uint8_t  s_prev_pattern   = LS_PAT_GAP;

static int16_t  s_out_left       = 0;   /* 当前实际下发的轮速（斜坡后） */
static int16_t  s_out_right      = 0;

static uint16_t s_cross_frames   = 0;
static uint16_t s_search_frames  = 0;   /* 本方向已转帧数 */
static uint16_t s_search_total   = 0;   /* 搜索总帧数 */
static int8_t   s_search_dir     = 1;   /* +1 往右找 / -1 往左找 */
static uint16_t s_capture_hold   = 0;
static uint16_t s_gap_tick       = 0;   /* 盲区内帧计数（给微摆定时换向用） */

/* ------------------------------ 工具函数 ------------------------------ */
static int16_t clamp_speed(int32_t v)
{
    if (v > MOTOR_TIM_PWM_MAX) return MOTOR_TIM_PWM_MAX;
    if (v < 0)                 return 0;     /* 内侧轮只减速，不反转 */
    return (int16_t)v;
}

static int16_t abs_i16(int16_t v) { return (v < 0) ? (int16_t)(-v) : v; }

/* 直接下发（状态切换、搜索旋转用） */
static void drive_now(int16_t left, int16_t right)
{
    s_out_left  = left;
    s_out_right = right;
    MotorTimPwm_SetLeft(left);
    MotorTimPwm_SetRight(right);
}

/* 带斜坡限制下发（正常循迹用）：避免轮速突变把车身甩出去 */
static void drive_ramp(int16_t left, int16_t right)
{
    int32_t dl = (int32_t)left  - s_out_left;
    int32_t dr = (int32_t)right - s_out_right;

    if (dl >  RAMP_STEP) left  = (int16_t)(s_out_left  + RAMP_STEP);
    if (dl < -RAMP_STEP) left  = (int16_t)(s_out_left  - RAMP_STEP);
    if (dr >  RAMP_STEP) right = (int16_t)(s_out_right + RAMP_STEP);
    if (dr < -RAMP_STEP) right = (int16_t)(s_out_right - RAMP_STEP);

    drive_now(left, right);
}

/* 进入"软着陆"：Kp 减半 + 限速，防止一压到线就猛打方向又冲出去 */
static void enter_capture(void)
{
    s_capture_hold = CAPTURE_HOLD_FRAMES;
    Pid_SetKp(&s_pid, PID_KP * CAPTURE_KP_SCALE);
    Pid_Reset(&s_pid);
    LineSensor_ClearGap();
}

static void enter_search(void)
{
    int8_t side = LineSensor_LastSide();
    int8_t trend = LineSensor_Trend();

    s_state         = ST_SEARCH;
    s_search_frames = 0;
    s_search_total  = 0;
    /* 往线最后所在的那一侧找；都没记忆时默认往右 */
    s_search_dir    = (side != 0) ? side : ((trend != 0) ? trend : 1);
    Pid_SetKp(&s_pid, PID_KP);
    Pid_Reset(&s_pid);
}

/* ------------------------------ 控制帧 ------------------------------ */
/**
  * @brief  一个控制帧（TIM7 中断里每 5ms 调用一次）
  */
static void Ctrl_Frame(void)
{
    uint8_t pat;
    int16_t e;
    float   u;
    int32_t scale;
    int16_t base_l, base_r, left, right;

    LineSensor_Update();
    pat = LineSensor_Pattern();

#if LED_DEBUG
    /* D1/D2/D3 = L/C/R，亮 = 白底（与循迹模块上的灯一致） */
    if (LineSensor_Bits() & 0x04) LED_Off(LED_D1); else LED_On(LED_D1);
    if (LineSensor_Bits() & 0x02) LED_Off(LED_D2); else LED_On(LED_D2);
    if (LineSensor_Bits() & 0x01) LED_Off(LED_D3); else LED_On(LED_D3);
    if (s_state == ST_SEARCH)     LED_On(LED_D4);  else LED_Off(LED_D4);
#endif

    switch (s_state)
    {
    /* ---------------- 正常循迹（含 000 盲区预测期） ---------------- */
    case ST_TRACK:
        if (pat == LS_PAT_ALL_BLACK)
        {
            s_state        = ST_CROSS;
            s_cross_frames = 0;
            Pid_SetKp(&s_pid, PID_KP);
            Pid_Reset(&s_pid);
            break;
        }

        /* 000 持续太久 -> 真的丢线了，升级为原地旋转搜索 */
        if (LineSensor_GapFrames() > GAP_MAX_FRAMES)
        {
            enter_search();
            break;
        }

        /* 从盲区/搜索重新压到线 -> 软着陆 */
        if (pat == LS_PAT_ON_LINE && s_prev_pattern != LS_PAT_ON_LINE)
        {
            enter_capture();
        }

        /* 软着陆计时：恢复 Kp */
        if (s_capture_hold > 0)
        {
            s_capture_hold--;
            if (s_capture_hold == 0) Pid_SetKp(&s_pid, PID_KP);
        }

        e = LineSensor_Error();
        u = Pid_Calc(&s_pid, (float)e);

        /* 弯道降速：|e| 越大基础速度越低 */
        scale = 1000 - (int32_t)SLOW_AMOUNT * abs_i16(e) / LS_ERR_MAX;
        if (pat == LS_PAT_GAP)
        {
            /* ---- 缝隙盲区：不能让车"直着走"，必须给一个横向动作 ----
             * 有趋势/方向记忆 -> 朝线所在侧定向靠；
             * 都没有（典型：正压中线 010 时线滑进 C-L / C-R 缝里）->
             * 左右微摆，让探头横向扫过黑线，哪边先压到线就往哪边回。
             * 注意：line_sensor 的虚拟偏差在这种情况下是 0，
             * 不加这段车会沿缝直走直到升级为旋转搜索并停机。 */
            int8_t  side  = LineSensor_LastSide();
            int8_t  trend = LineSensor_Trend();
            int16_t bias;

            if (s_gap_tick < 60000u) s_gap_tick++;

            if (trend != 0 || side != 0)
            {
                bias = (int16_t)(GAP_BIAS * ((trend != 0) ? trend : side));
            }
            else
            {
                bias = (int16_t)((((s_gap_tick / GAP_DITHER_FRAMES) & 1u) ? -1 : 1) * GAP_DITHER_AMP);
            }
            u += (float)bias;

            scale = (int32_t)((float)scale * GAP_SPEED_SCALE);
        }
        else
        {
            s_gap_tick = 0;
        }
        base_l = (int16_t)((int32_t)BASE_LEFT_SPEED  * scale / 1000);
        base_r = (int16_t)((int32_t)BASE_RIGHT_SPEED * scale / 1000);

        left  = clamp_speed((int32_t)base_l + (int32_t)u);
        right = clamp_speed((int32_t)base_r - (int32_t)u);

        if (s_capture_hold > 0)
        {
            if (left  > CAPTURE_MAX_SPEED) left  = CAPTURE_MAX_SPEED;
            if (right > CAPTURE_MAX_SPEED) right = CAPTURE_MAX_SPEED;
        }

        drive_ramp(left, right);
        break;

    /* ---------------- 111 全黑：直行冲过横线 ---------------- */
    case ST_CROSS:
        if (pat != LS_PAT_ALL_BLACK)
        {
            /* 出来了 -> 回循迹并软着陆 */
            s_state = ST_TRACK;
            enter_capture();
            break;
        }
        if (s_cross_frames < 60000u) s_cross_frames++;
        if (s_cross_frames > CROSS_MAX_FRAMES)
        {
            s_state = ST_STOP;             /* 全黑 2s：终点横线 */
            break;
        }
        drive_ramp(CROSS_SPEED_LEFT, CROSS_SPEED_RIGHT);
        break;

    /* ---------------- 丢线：原地旋转找线 ---------------- */
    case ST_SEARCH:
        if (LineSensor_Bits() != 0)
        {
            /* 任一探头重新压到黑线 -> 捕获，回循迹并软着陆 */
            s_state = ST_TRACK;
            enter_capture();
            break;
        }
        if (s_search_frames < 60000u) s_search_frames++;
        if (s_search_total  < 60000u) s_search_total++;

        if (s_search_frames >= SEARCH_TURN_FRAMES)
        {
            s_search_dir    = (int8_t)(-s_search_dir);   /* 单向找不到 -> 反向摆头 */
            s_search_frames = 0;
        }
        if (s_search_total >= SEARCH_MAX_FRAMES)
        {
            s_state = ST_STOP;
            break;
        }

        if (s_search_dir > 0)                            /* 往右找：左轮进 + 右轮退 */
        {
            drive_now(SEARCH_SPEED, (int16_t)(-SEARCH_SPEED));
        }
        else                                              /* 往左找：左轮退 + 右轮进 */
        {
            drive_now((int16_t)(-SEARCH_SPEED), SEARCH_SPEED);
        }
        break;

    /* ---------------- 停机 ---------------- */
    case ST_STOP:
    default:
        drive_now(0, 0);
        break;
    }

    s_prev_pattern = pat;
}

/* ------------------------------ 自检模式 ------------------------------ */
#if CAR_TEST_MODE == 1
static void Motor_SelfTest(void)
{
    while (1)
    {
        MotorTimPwm_SetLeft(800);  MotorTimPwm_SetRight(800);   TimerCtrl_WaitMs(2000);
        MotorTimPwm_Stop();                                   TimerCtrl_WaitMs(1000);
        MotorTimPwm_SetLeft(-800); MotorTimPwm_SetRight(-800); TimerCtrl_WaitMs(2000);
        MotorTimPwm_Stop();                                   TimerCtrl_WaitMs(1000);
    }
}
#elif CAR_TEST_MODE == 2
static void Sensor_SelfTest(void)
{
    while (1)
    {
        uint8_t b = Track_Read();
        if (b & 0x04) LED_Off(LED_D1); else LED_On(LED_D1);
        if (b & 0x02) LED_Off(LED_D2); else LED_On(LED_D2);
        if (b & 0x01) LED_Off(LED_D3); else LED_On(LED_D3);
        TimerCtrl_WaitMs(20);
    }
}
#endif

/* ------------------------------ main ------------------------------ */
int main(void)
{
    LED_Init();
    MotorTimPwm_Init();       /* TIM3 四通道硬件 PWM，初始停 */
    Track_Init();
    LineSensor_Init();
    TimerCtrl_Init(FRAME_MS); /* TIM7 周期中断 = 控制帧节拍 */

#if CAR_TEST_MODE == 1
    Motor_SelfTest();
#elif CAR_TEST_MODE == 2
    Sensor_SelfTest();
#else
    Pid_Init(&s_pid, PID_KP, PID_KI, PID_KD, (float)PID_OUT_MAX, (float)PID_I_SEP);
    TimerCtrl_SetCallback(Ctrl_Frame);   /* 帧回调在 TIM7 中断里执行 */

    /* 主循环不再做控制，全部交给定时器中断；这里只做喂狗/空转 */
    while (1)
    {
        /* 留空：需要加"按键启动 / 串口调参"时写在这里 */
    }
#endif
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
