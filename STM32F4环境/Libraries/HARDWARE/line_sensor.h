#ifndef __LINE_SENSOR_H
#define __LINE_SENSOR_H

#include "stm32f4xx.h"

/* ---------------------------------------------------------------
 * 虚拟传感器：把 3 路数字红外（L/C/R）包装成"连续偏差 + 状态预测"
 *
 * 物理限制：只有 3 路开关量，偏差天然只有 5 档
 *   010 -> 0    110 -> -500   011 -> +500   100 -> -1000   001 -> +1000
 * 直接拿这 5 档去控车，直道上必然"画龙"。这里做三件事把它变连续：
 *
 *   ① 3 帧多数表决滤波 —— 数字量抖动是摆动的主要来源之一
 *   ② 加权平均虚拟中心偏差 e = Σ(w_i·b_i) / Σb_i（w = -1000/0/+1000）
 *      "压几路"被归一化掉，黑线宽窄变化不会让偏差跳档
 *   ③ 状态机 + 历史记忆预测：000（缝隙盲区/丢线）时，用"上一次有效
 *      偏差 + 线移动趋势"外推出一个虚拟偏差继续喂给 PID，
 *      而不是停车或无方向左右摆
 *
 * 偏差符号约定：线偏右 e > 0（需要车头右转），线偏左 e < 0。
 * 接线：L->PB6(P8-13)  C->PE5(P8-14)  R->PE6(P8-15)；1=黑线，0=白底
 * --------------------------------------------------------------- */

#define LS_ERR_MAX          1000        /* 偏差量程 ±1000（千分比） */

/* 路面分类 */
#define LS_PAT_ON_LINE      0           /* 至少一路压线，且不是 101 */
#define LS_PAT_GAP          1           /* 000 三路全白：缝隙盲区或丢线 */
#define LS_PAT_ALL_BLACK    2           /* 111 三路全黑：横线 / 宽线 / 终点 */
#define LS_PAT_INVALID      3           /* 101 左右同时压线而中间空：无效帧 */

/* 虚拟传感器内部状态（对应"状态机与历史记忆预测"） */
#define LS_ST_ON_TRACK      0
#define LS_ST_LOST_LEFT     1           /* 线最后在左侧消失 */
#define LS_ST_LOST_RIGHT    2           /* 线最后在右侧消失 */
#define LS_ST_CROSSING      3           /* 正在通过全黑区（横线） */

void     LineSensor_Init(void);         /* 内部调用 Track_Init() */
void     LineSensor_Update(void);       /* 每个控制帧调用一次 */

uint8_t  LineSensor_Raw(void);          /* 本帧原始读数 bit2=L bit1=C bit0=R */
uint8_t  LineSensor_Bits(void);         /* 多数表决后的读数 */
uint8_t  LineSensor_Pattern(void);      /* LS_PAT_xxx */
uint8_t  LineSensor_State(void);        /* LS_ST_xxx */

int16_t  LineSensor_Error(void);        /* 虚拟偏差 -1000..+1000（含预测） */
int16_t  LineSensor_LastError(void);    /* 最近一次"真实"偏差（不含预测） */
int8_t   LineSensor_LastSide(void);     /* 线最后所在侧：-1 左 / 0 中 / +1 右 */
int8_t   LineSensor_Trend(void);        /* 线移动趋势：-1 向左 / 0 不动 / +1 向右 */
uint16_t LineSensor_GapFrames(void);    /* 连续 000 的帧数 */
void     LineSensor_ClearGap(void);     /* 手动清零 000 计数（状态机接管时用） */

#endif /* __LINE_SENSOR_H */
