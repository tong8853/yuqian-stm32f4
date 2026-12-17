#include "line_sensor.h"
#include "track.h"

/* ---------------- 可调参数 ---------------- */
#define LS_FILTER_FRAMES        3       /* 多数表决窗口（3 帧） */
#define LS_ERR_LPF_SHIFT        1       /* 偏差一阶低通：0=不滤，1=1/2，2=1/4
                                         * 把 5 档阶跃抹成连续量，D 项才有意义 */
#define LS_SIDE_TH              250     /* |e| 超过它才算"线在这一侧" */
#define LS_TREND_TH             250     /* 偏差变化超过它才算"线在移动" */
#define LS_CENTER_CLEAR_FRAMES  100     /* 连续这么多帧正压中线才清空方向记忆
                                         * 100 帧 = 500ms：保留方向记忆更久，
                                         * 减少"正压中线时线滑进缝里"丢失方向 */
#define LS_GAP_EXTRAP_STEP      40      /* 000 期间每帧向趋势方向外推的偏差量 */
#define LS_GAP_EXTRAP_MAX       600     /* 外推上限（防止越推越猛） */
#define LS_GAP_PUSH             400     /* trend=0 时按 last_side 给的定向推力 */
/* ------------------------------------------ */

static uint8_t  s_hist[LS_FILTER_FRAMES];
static uint8_t  s_raw     = 0;
static uint8_t  s_bits    = 0;
static uint8_t  s_pattern = LS_PAT_GAP;
static uint8_t  s_state   = LS_ST_ON_TRACK;

static int16_t  s_err      = 0;         /* 输出偏差（含预测） */
static int16_t  s_err_raw  = 0;         /* 本帧算出的偏差（未低通） */
static int16_t  s_last_err = 0;         /* 最近一次真实偏差 */
static int8_t   s_last_side = 0;
static int8_t   s_trend     = 0;
static uint16_t s_gap_frames    = 0;
static uint16_t s_center_frames = 0;
static uint8_t  s_hist_cnt      = 0;

static int16_t clamp_err(int32_t v)
{
    if (v >  LS_ERR_MAX) return  LS_ERR_MAX;
    if (v < -LS_ERR_MAX) return -LS_ERR_MAX;
    return (int16_t)v;
}

void LineSensor_Init(void)
{
    uint8_t i;
    Track_Init();
    for (i = 0; i < LS_FILTER_FRAMES; i++) s_hist[i] = 0;
    s_bits = 0; s_raw = 0; s_pattern = LS_PAT_GAP; s_state = LS_ST_ON_TRACK;
    s_err = 0; s_err_raw = 0; s_last_err = 0;
    s_last_side = 0; s_trend = 0;
    s_gap_frames = 0; s_center_frames = 0; s_hist_cnt = 0;
}

/* 3 帧多数表决：bit2/bit1/bit0 各自独立表决 */
static uint8_t vote_filter(uint8_t raw)
{
    uint8_t i, out = 0;
    for (i = 0; i < LS_FILTER_FRAMES - 1; i++) s_hist[i] = s_hist[i + 1];
    s_hist[LS_FILTER_FRAMES - 1] = raw;
    if (s_hist_cnt < LS_FILTER_FRAMES) s_hist_cnt++;

    for (i = 0; i < 3; i++)
    {
        uint8_t mask = (uint8_t)(1u << i);
        uint8_t cnt  = 0, j;
        for (j = 0; j < LS_FILTER_FRAMES; j++)
        {
            if (s_hist[j] & mask) cnt++;
        }
        /* 窗口未填满时直接用最新值，避免开机头两帧全 0 误判成丢线 */
        if (s_hist_cnt < LS_FILTER_FRAMES) cnt = (raw & mask) ? LS_FILTER_FRAMES : 0;
        if (cnt * 2u > LS_FILTER_FRAMES) out |= mask;
    }
    return out;
}

void LineSensor_Update(void)
{
    uint8_t b, cnt, i;
    int32_t sum_w = 0;
    int16_t e;

    s_raw  = Track_Read();
    b      = vote_filter(s_raw);
    s_bits = b;

    cnt = (uint8_t)(((b >> 2) & 1u) + ((b >> 1) & 1u) + (b & 1u));

    if (cnt == 0)
    {
        /* ---------- 000：缝隙盲区 / 丢线 -> 状态机预测 ----------
         * 车大概率还在线上（黑线比探头间距窄，从缝里漏过去），
         * 用"上一次偏差 + 趋势"外推一个虚拟偏差继续控车。 */
        int32_t pred;

        if (s_gap_frames < 60000u) s_gap_frames++;

        if (s_trend != 0)
        {
            int32_t push = (int32_t)s_gap_frames * LS_GAP_EXTRAP_STEP;
            if (push > LS_GAP_EXTRAP_MAX) push = LS_GAP_EXTRAP_MAX;
            pred = (int32_t)s_last_err + (int32_t)s_trend * push;
        }
        else if (s_last_side != 0)
        {
            pred = (int32_t)s_last_err + (int32_t)s_last_side * LS_GAP_PUSH;
        }
        else
        {
            pred = s_last_err;              /* 无趋势无记忆：保持上次偏差 */
        }

        s_pattern = LS_PAT_GAP;
        s_err_raw = clamp_err(pred);
        if (s_last_side < 0)       s_state = LS_ST_LOST_LEFT;
        else if (s_last_side > 0)  s_state = LS_ST_LOST_RIGHT;
        else                       s_state = LS_ST_ON_TRACK;
    }
    else if (b == 0x07)
    {
        /* ---------- 111：横线 / 宽线 / 终点 ---------- */
        s_pattern = LS_PAT_ALL_BLACK;
        s_state   = LS_ST_CROSSING;
        s_gap_frames = 0;
        s_err_raw = 0;                      /* 按直行处理，交给上层状态机决定冲过去还是停 */
    }
    else if (b == 0x05)
    {
        /* ---------- 101：左右同时压线、中间空 -> 无效帧 ----------
         * 保持上一次偏差，不破坏方向记忆 */
        s_pattern = LS_PAT_INVALID;
        s_gap_frames = 0;
        s_err_raw = s_last_err;
    }
    else
    {
        /* ---------- 正常压线：加权平均虚拟中心偏差 ----------
         * w = {-1000, 0, +1000}，e = Σ(w_i·b_i) / Σb_i */
        static const int16_t w[3] = { -LS_ERR_MAX, 0, LS_ERR_MAX };
        for (i = 0; i < 3; i++)
        {
            if (b & (uint8_t)(1u << (2 - i))) sum_w += w[i];   /* bit2=L bit1=C bit0=R */
        }
        e = (int16_t)(sum_w / (int32_t)cnt);

        s_pattern    = LS_PAT_ON_LINE;
        s_gap_frames = 0;
        s_err_raw    = e;

        /* --- 趋势：偏差往哪边走 --- */
        if (e - s_last_err >  LS_TREND_TH) s_trend =  1;
        else if (e - s_last_err < -LS_TREND_TH) s_trend = -1;

        /* --- 方向记忆：偏侧立刻更新，正压中线持续一段时间才清零 --- */
        if (e >  LS_SIDE_TH)
        {
            s_last_side = 1;  s_center_frames = 0;
        }
        else if (e < -LS_SIDE_TH)
        {
            s_last_side = -1; s_center_frames = 0;
        }
        else
        {
            if (s_center_frames < 60000u) s_center_frames++;
            if (s_center_frames >= LS_CENTER_CLEAR_FRAMES) s_last_side = 0;
        }

        s_last_err = e;
        s_state    = LS_ST_ON_TRACK;
    }

    /* 偏差一阶低通：把 5 档阶跃抹成连续量 */
#if LS_ERR_LPF_SHIFT == 0
    s_err = s_err_raw;
#else
    s_err = (int16_t)(s_err + ((s_err_raw - s_err) >> LS_ERR_LPF_SHIFT));
#endif
}

uint8_t  LineSensor_Raw(void)       { return s_raw; }
uint8_t  LineSensor_Bits(void)      { return s_bits; }
uint8_t  LineSensor_Pattern(void)   { return s_pattern; }
uint8_t  LineSensor_State(void)     { return s_state; }
int16_t  LineSensor_Error(void)     { return s_err; }
int16_t  LineSensor_LastError(void) { return s_last_err; }
int8_t   LineSensor_LastSide(void)  { return s_last_side; }
int8_t   LineSensor_Trend(void)     { return s_trend; }
uint16_t LineSensor_GapFrames(void) { return s_gap_frames; }

void LineSensor_ClearGap(void)
{
    s_gap_frames = 0;
}
