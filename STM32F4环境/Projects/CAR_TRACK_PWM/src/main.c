/**
  ******************************************************************************
  * @file    CAR_TRACK_PWM/src/main.c
  * @brief   循迹小车 · 重构版（2026-12-17）
  *
  * 架构：传感器查表解码 → 显式状态机决策 → 执行器（连续 PWM / 脉冲步进）
  *
  *   [传感器层] 每周期 3 次多数表决 → idx = (L<<2)|(C<<1)|R → SENSE_TAB[idx]
  *              → { 偏差 e(-2..+2), 类别 }，8 种组合全覆盖，不再有 if 链漏判
  *   [决策层]   6 个显式状态，每周期只做一件事：
  *                ST_TRACK  有线：比例差速；|e|=2 持续 80ms → 两轮反向原地转（半径≈0）
  *                ST_GAP    短时 000：按 last_e 外推 + 朝 last_dir 定向扫描
  *                ST_SEARCH 长时 000：前进摆头 → 原地转摆头 → 超时重启（不永久死停）
  *                ST_CROSS  111：慢速 + 微摆头，区分「直角弯前横线」与「终点厚带」
  *                ST_EDGE   101：两侧压线，按 last_dir 温和靠线
  *                ST_STOP   终点停机
  *   [执行层]   CTRL_MODE 0 = 连续 PWM；1 = 脉冲步进（一突一突）。决策层完全共用
  *
  * 相比旧版的关键变化：
  *   1. 记忆变量由 4 套（last_side / last_sensor / trend / trend_age）合并为
  *      last_e（最后有效偏差，5 档刻度本身就等价于半格位置）+ last_dir（最近非零方向）
  *   2. 000 由「四层 if 链」改为 GAP → SEARCH 两个状态，升级条件 = 周期数
  *   3. 急弯 |e|=2 持续 80ms → 两轮反向原地转（双轮前驱，转弯半径≈0）；
  *      比例差速时内轮**允许反转**（REVERSE_TURN_ENABLE），外推内拉，半径约减半
  *   4. 111 不再直接停车：慢速 + 微摆头探测；穿过横线后若摆头搜索 2.5s 仍找不到线
  *      → 判终点厚带停车（直角弯前的横线后面有线，一定能搜到）
  *   5. 传感器 3 次多数表决抗抖动；所有时间参数经 MS2CYC() 统一两种模式
  *   6. 曲率自适应降速（CURVE_ADAPT_ENABLE）：实测线宽 1cm < 探头间距 1.75cm。
  *      探头排与黑线夹角 θ 时相邻探头投影间距 = 1.75·cosθ：正常循迹（θ<15°）下
  *      110/011 不会出现，偏差只有 0/±2 三档；e=±1 一旦出现说明车身已歪 ≈30° 以上。
  *      缺的信息用时间补：偏差活动度（漏积分器）+ 左右翻转频率 → 估曲率 → 选基准速度；
  *      降速立即生效，回升走斜坡（防出弯瞬间满速冲进下一弯）；e=±1 也按急弯处理
  *
  * ★ 接线见同目录 CAR_TRACK_PWM_引脚连接.md ★
  *   电机  P8-8~11 = PC6~PC9（TIM3 CH1~4，1kHz，低有效，CCR = 拉低占比 0~1000）
  *         PC6=B-2A 左前进  PC7=B-1A 左后退  PC8=A-1B 右前进  PC9=A-1A 右后退
  *   循迹  P8-13/14/15 = PB6/PE5/PE6（1=黑线/模块灯灭，0=白底/模块灯亮）
  *   YL-86 低电平有效；两轮同向 = 前进/后退，两轮反向 = 原地转
  ******************************************************************************
  */

#include "main.h"
#include "motor_pwm_tim.h"
#include "track.h"
#include "delay.h"
#include "led.h"
#include "beep.h"
#include "timer_ctrl.h"      /* ★ 20:22 TIM7 帧节拍中断 */

/* ============================ 开关 ============================ */
/* CAR_TEST_MODE : 0 正式循迹 / 1 前进后退自检 / 2 占空比阶梯 / 3 原地转一圈标定
 *                 / 4 内轮反转自检 / 5 反转死区门限扫描 / 6 前进门限扫描
 *                 （1、2、4、5、6 要架空；3 架空或放地上都行） */
#define CAR_TEST_MODE       0
/* CTRL_MODE     : 0 连续 PWM（默认）/ 1 脉冲步进（一突一突） */
#define CTRL_MODE           0

/* ============================ 参数 ============================ */
/* ★ 20:22 改用 TIM7 定时器中断驱动（原来主循环 Mdelay_Lib 轮询）：
 *   整个 sense → decide → actuate 搬进 1kHz 中断，响应从 10ms 降到 1ms，
 *   且节拍由硬件保证，不再被主循环里的其它代码拖乱。
 *   所有时间参数都经 MS2CYC() 换算成周期数，所以改 FRAME_MS 不影响任何时间语义，
 *   只有「切片周期」需要单独注意（见 REV_SLICE_MS）。 */
#define FRAME_MS            5       /* 中断周期 5ms = 200Hz */
/* CTRL_MODE 1（脉冲步进）依赖 Mdelay_Lib 阻塞等待，在中断里不可用 → 已停用 */
#if CTRL_MODE == 1
#error "CTRL_MODE 1（脉冲步进）在定时器中断驱动下不可用：请保持 CTRL_MODE 0"
#endif
#define CYC_MS              FRAME_MS
/* 毫秒 → 周期数（至少 1，避免 0 造成除零） */
#define MS2CYC(ms)          (((ms) / CYC_MS) > 0 ? ((ms) / CYC_MS) : 1)

/* ---------- 基础运动 ---------- */
#define SPEED_PROFILE       0       /* 0 = 900/1000（当前）/ 1 = 750/830（保守：蛇形还冲就烧这个） */
#if SPEED_PROFILE == 1
#define BASE_LEFT           750     /* 左轮直行基准（实测左 90% / 右 100% 才跑直线） */
#define BASE_RIGHT          830
#else
#define BASE_LEFT           900
#define BASE_RIGHT          1000
#endif
#define KP_TURN             400     /* 偏差每 1 档，左右各让 400（合 800 差速） */
#define SLOW_LEFT           450     /* 慢行基准（盲区/横线/软着陆），保持 90:100 配平 */
#define SLOW_RIGHT          500
#define SLOW_KP             200     /* 慢行时差速减半 */

/* ---------- 急弯：两轮反向原地转（转弯半径≈0） ---------- */
#define SHARP_HOLD_MS       80      /* |e|=2 连续 80ms 仍未回正 → 判急弯 */
#define SPIN_SPEED          750     /* 原地转轮速（千分比） */

/* ---------- 内轮反转差速（2026-12-17 18:16 新增，19:35 按死区标定收敛）----------
  * 旧版比例差速把内轮硬钳到 0：内轮最多停转、绝不反转 → 半径大，急弯转不过去，
  * 只能等 sharp_cnt 攒够 50~150ms 才进原地转，白白错过时机。
  * 现在内轮允许反转：外轮推、内轮反向拉，转弯半径随反转量近似线性减小。
  * ★ 死区标定后（门限 700）：反转量 < 250 只有 1~2 拍，顿挫重且转不动 → 直接不反转。
  *   所以「小幅值反转」这条路彻底封死，要么给够（≥250 → 3 拍以上），要么不给。
  *   · e=±2 普通弯：rev 500 → 800 幅值 × 5/8 拍，实测连续反转，半径约减半
  *   · 蛇形档：反转量整体关闭（见下），防左右来回翻时甩尾
  *   · 软着陆期（刚找回线）反转量减半，避免一压线就猛打
  * REVERSE_TURN_ENABLE = 0 → 内轮钳回 0，行为与改动前完全一致（对照 hex） */
#define REVERSE_TURN_ENABLE  1
#define INNER_REVERSE_GAIN   250    /* 每档 |e| 内轮额外反转量（千分比，平均值） */
#define INNER_REVERSE_MAX    500    /* 普通弯内轮反转上限（5/8 拍，别太猛，否则变原地打转） */
/* 蛇形档反转：实测甩尾风险高，且小幅值反转落在顿挫区 → 关掉，内轮最多停转 */
#define SERP_REVERSE_GAIN    0
#define SERP_INNER_REV_MAX   0

/* ---------- 电机起转死区补偿（2026-12-17 18:45 新增，19:05 通用化，19:35 收敛）----------
  * ★ 实测门限（架空）：
  *   反转（MODE 5）300/500 不转，700 起转，780/800/850/1000 都能转
  *   前进（MODE 6）300/500 不转，700 起转，800/850/1000 都能转
  *   → 双向死区上限都在 500~700 之间，门限值 700。
  * 后果（这是「假减速」的根源）：慢速档 SLOW 450/500、SERP 380/420、CROSS 380/420、
  *   搜索摆头 520/580 全部低于门限 → 原本车在缝隙/横线/蛇形里其实是**停着等**，不是慢走；
  *   内轮反转量 250/400（蛇形档 100~250）同理 → 内轮被拖住，急弯转不过去。
  * 做法：低于门限的占空比一律改用**固定幅值 + 时间切片**输出 ——
  *   每个切片周期（REV_SLICE_MS）里只有 on 拍输出 ±DUTY_MIN，其余拍输出 0。
  *   平均力矩 ≈ 目标值，且每次出力都真能起转。
  * ★ 实测切片成立：850 幅值 × 3/8 拍（平均 250）一顿一顿地转；× 5/8 拍（平均 500）连续转。
  *   → 平均量 ≥ 500 时已接近连续，< 500 才有明显顿挫。
  * ★ 20:22 帧周期 10ms→5ms 后，切片周期必须按**毫秒**锚定，不能跟着帧数走：
  *   80ms 是实测能起转的最短持续量，缩到 16ms 电机根本转不动。 */
#define REV_DEADZONE_COMP   1
#define REV_DUTY_MIN        800   /* 反转切片幅值：门限 700，留 100 余量（电池掉电也不至失效） */
#define REV_SLICE_MS        80    /* 切片周期 80ms（实测起转所需，不能压缩） */
#define REV_SLICE_CYC       MS2CYC(REV_SLICE_MS)   /* = 16 拍 @5ms */
#define REV_MIN_AVG         250   /* 平均反转量低于此值不反转（内轮停转即可）：250 才有 5 拍，顿挫已重 */

#define FWD_DEADZONE_COMP   1
#define FWD_DUTY_MIN        800   /* 前进切片幅值：门限 700，同样留 100 余量 */
#define FWD_MIN_AVG         250   /* 前进平均量低于此值直接停转（1~2 拍太短，转不动只剩抖动） */

/* ---------- 蛇形弯专用（左右来回翻时） ----------
  * ★ 死区标定后重调（19:35）：380/420 原本低于门限 700 → 车在蛇形里其实是停着等。
  *   现在走切片：800 幅值 × 4/8 拍。但实测 3/8 拍明显顿挫、5/8 拍才连续，
  *   4/8 拍处在临界 → 抬到 500/540（5/8 拍，实测连续），宁可稍快也别抖着失控。 */
#define SERP_LEFT           500     /* 蛇形档基准：切片 5/8 拍，实测连续 */
#define SERP_RIGHT          540
#define SERP_SHARP_MS       150     /* 蛇形里别急着原地转（会甩出去），先差速顶 150ms */

/* ---------- 缝隙盲区（短时 000：黑线窄于探头间距，线卡在 L-C / C-R 之间） ---------- */
#define GAP_HOLD_MS         400     /* 400ms 内当缝隙盲区：外推 + 定向扫描，不猛转 */
#define GAP_WIGGLE_AMP      320     /* 扫描摆幅：让探头横向扫过黑线 */
#define GAP_WIGGLE_MS       50      /* 扫描换向周期 */
#define GAP_BIAS            200     /* 朝线所在侧的整体偏置 */

/* ---------- 线尾 / 折返角（2026-12-17 18:10 新增） ----------
  * 赛道左下是约 134° 锐角折返：车到顶点线就结束，探头读 000，而折返后的线在车**后方**。
  * 此时绝不能继续往前冲（冲过顶点就没有回头路）→ 稳定循迹后突现 000 且持续 120ms
  * → 判「线结束/折返」→ 立刻停车 → 原地转扫一整圈找线。
  * 缝隙盲区只有 2.5mm 宽，横向漂过去通常 <50ms，120ms 门限能把它过滤掉。 */
#define LINE_END_ENABLE     1
#define LINE_END_STABLE_MS  300     /* 之前连续 010 达 300ms 才算「稳定循迹」 */
#define LINE_END_MS         120     /* 稳定循迹后 000 持续 120ms → 判线尾 */

/* ---------- 丢线搜索（长时 000） ----------
  * ★ 18:10 顺序反转：先原地转扫一整圈（不位移、覆盖 360°），再前进摆头。
  *   折返角 / 直角弯的线在车后方，只有原地转扫得到；前进摆头只适合「线还在前面」。
  * ★ 18:29 实测标定（CAR_TEST_MODE 3，±700 两轮反向）：10s 转 3 圈 → 一圈 3333ms，
  *   角速度 ≈ 108°/s。折算：45° ≈ 417ms、90° ≈ 833ms、134° 折返 ≈ 1240ms、180° ≈ 1670ms。
  *   旧值 1500ms 只能转 162°，扫不到车后方 → 这就是折返角找不回线的原因之一。
  * ★ 19:58 按「丢线来源」分三档扫角（原先不管什么情况都扫一整圈，普通弯道白白转 3.4s）：
  *   普通弯道（缝隙超时升级，line_end=0）→ 只扫 45°，线大概率还在前方偏侧，速战速决
  *   直角弯（刚穿过横线 111）           → 扫 ~108°，线在侧面 90°，留余量
  *   折返角（稳定循迹后线突然消失）      → 扫一整圈，线在车后方
  *   渐进升级：阶段 A 扫完没找到 → 进阶段 B 前进摆头 → 再回阶段 A 时一律升到一整圈，
  *   保证「先快后全」，不会因为首轮范围小就永久丢线。 */
#define SEARCH_SPIN_MS_NORMAL 420    /* 普通弯道：45°（417ms） */
#define SEARCH_SPIN_MS_CROSS  1000   /* 直角弯：~108°（线在侧面 90°，留余量） */
#define SEARCH_SPIN_MS_ANGLE  3400   /* 折返角：一整圈（实测 3333ms，留余量）；也是升级后的上限 */
#define SEARCH_SPIN_MS       SEARCH_SPIN_MS_ANGLE   /* 兼容旧引用 */
#define SEARCH_SPIN_SPEED    700
/* 阶段 B：★ 20:15 弃用「前进摆头」，改为**短距直行**。
 *   弃用原因：摆头 = 前进中左右扭，会一头扎进横线/厚带，和 ST_CROSS 的转向逻辑抢方向。
 *   但阶段 A 纯原地转有个硬伤：车不位移，线在**前方远处**时永远扫不到（探头只在原地画圈）。
 *   所以保留一段「不摆头的短距直行」补覆盖 —— 只走直线，不扭车头，不会和 111 转向冲突。 */
#define SEARCH_ADV_MS       400     /* 阶段 B：短距直行时长（慢速，约 3~4cm） */
#define SEARCH_ADV_LEFT     520     /* 直行速度（切片 5/8 拍，实测连续） */
#define SEARCH_ADV_RIGHT    580
#define SEARCH_MAX_MS       10000   /* 单轮搜索上限 10s（= 一整圈 3.4s + 直行 0.4s + 换向余量） */
#define SEARCH_REST_MS      300     /* 重启前短停 300ms */

/* ---------- 横线 / 终点判别（111 三路全黑） ----------
  * ★ 20:05：111 时不再慢速直行 + 微摆头，改为「延续 last_dir 转弯方向」，转到灯变化为止。
  * ★ 20:15：终点检测统一 100ms，并改成「疑似 → 确认」两段式（见下）。
  *   为什么不能 100ms 直接停：实测转向 ≈108~115°/s，111 期间车正在转，
  *   要把探头排转出 1cm 宽的横线约需 106ms —— 和 100ms 几乎相等，直接停必然误判直角弯。
  *   两段式：111 满 100ms → 标记疑似；继续转，若到 CROSS_CONFIRM_MS 仍全黑（转不出去）
  *   → 确认是厚带 → ST_STOP。直角弯会在确认前转出横线，疑似标记自动作废。 */
#define CROSS_TURN_OUTER     1000   /* 外轮满速推 */
#define CROSS_TURN_REV       500    /* 内轮反向拉：500 → 切片 5/8 拍，实测连续 */
#define CROSS_STOP_MS       100     /* ① 疑似门限：111 持续 100ms 仍全黑 → 标记疑似终点 */
#define CROSS_CONFIRM_MS    400     /* ② 确认门限：疑似后继续转，到 400ms 仍全黑 → 确认终点停机 */
/* ★ 20:35 新增：退出 111 后的「转向保持」窗口。
 *   故障现象：急弯处 111 时车没有一直按原方向转，而是开始左右摆头。
 *   原因：探头排是**一点点**转出横线的，中间必然出现 110/011/101 这类半压线读数，
 *     于是 state_update() 里 from 已不是 ST_CROSS，下一帧 000 就掉进 ST_GAP，
 *     被 move_gap() 的 GAP_WIGGLE_AMP 320 / 50ms 摆头接管 —— 方向丢失。
 *   做法：111 消失后 CROSS_HOLD_MS 内，只要读数不是「正中压线 010」，
 *     一律维持锁存方向继续转（不进 ST_GAP / ST_EDGE / ST_TRACK）。
 *     读到 010 = 真的转到线上了 → 立刻回正常循迹。
 *   时长按实测角速度 ≈108°/s 取 250ms ≈ 27°，足够跨过横线边缘的抖动帧。 */
#define CROSS_HOLD_MS       250
/* CROSS_PROBE_MS 已废弃（20:15）：退出 111 后的找线**不再限时**。
 *   原语义「退出 111 后 N ms 找不到线 → 终点」与直角弯冲突：退出 111 时车只转了约 11°，
 *   离侧面 90° 的线还差 60~70°（≈600ms），限时必误判。终点判定改为只看 111 能否转出去。 */
#define STOP_RECOVER        0       /* 1 = 停机后重新压到线则恢复循迹（调试用） */

/* ---------- 捕获软着陆（刚找回线，别立刻猛打方向又冲出去） ---------- */
#define SOFT_HOLD_MS        150
#define SOFT_MAX_SPEED      800

/* ---------- 曲率自适应降速（2026-12-17 17:55 新增，纯软件补偿） ----------
  * 硬件事实：线宽 1cm < 探头间距 1.75cm。探头排与黑线夹角 θ 时，相邻探头的
  * 投影间距 = 1.75·cosθ，所以正常循迹（θ < 15°）下 110/011 不会出现，
  * 偏差只有 0 / ±2 三档，没有中间档可用来做「缓弯温和修正」。
  * 缺的信息用「时间」补：最近偏差活动度 + 左右翻转频率 → 估曲率 → 选基准速度。
  *   · 降速立即生效（看到偏差那一帧就慢下来），回升走斜坡（防出弯瞬间满速冲进下一弯）
  *   · 蛇形弯 = 左右来回翻 → flip_score 高 → 强制慢速档
  *   · e=±1 只在车身歪 ≈30° 以上时才出现 → 视为严重偏航，直接按急弯处理
  * CURVE_ADAPT_ENABLE = 0 时行为与改动前完全一致（对照 hex） */
#define CURVE_ADAPT_ENABLE  1
#define ADAPT_MID_LEFT      700     /* 中速档基准（进入弯道） */
#define ADAPT_MID_RIGHT     780
#define ADAPT_ACCEL_STEP    6       /* 每周期回升步长（千分比）：450→900 约 750ms */
#define ADAPT_SCORE_STEP    16      /* 每周期每档 |e| 贡献的活动度 */
#define ADAPT_SCORE_SHIFT   5       /* 衰减：score = score*31/32，回正后约 270ms 才回升 */
#define ADAPT_THR_MID       30      /* 活动度 ≥ 30 → 中速档（|e|=2 一帧即触发） */
#define ADAPT_THR_SLOW      110     /* 活动度 ≥ 110 → 慢速档（约连续 40ms 偏差） */
#define ADAPT_FLIP_STEP     60      /* 每次左右翻转加 60，每周期衰减 1（约 600ms 记忆） */
#define ADAPT_FLIP_THR      120     /* 翻转分 ≥ 120（2 次翻转内）→ 判蛇形，强制蛇形档 */
#define ADAPT_SCORE_FLOOR   110     /* 离开 ST_TRACK 期间活动度下限，回来后从慢速起步 */

#if CURVE_ADAPT_ENABLE
#define SHARP_HOLD_MS_EFF   50      /* 自适应开启：更早介入原地转（等效多留 30ms） */
#else
#define SHARP_HOLD_MS_EFF   SHARP_HOLD_MS
#endif

/* ---------- 折返顶点：101/111 短时出现不当岔口/终点 ---------- */
#define EDGE_GRACE_MS       200     /* 101 出现的前 200ms 先慢速直行，别按 last_dir 靠线 */

/* ---------- 传感器 ---------- */
#define SENSOR_VOTES        3       /* 每周期采样次数（奇数），多数表决抗抖动 */

/* ---------- 自检模式 ---------- */
#define TEST_SPEED          800
#define TEST_RUN_MS         2000
#define TEST_PAUSE_MS       1000

/* ---------- 原地转一圈标定（CAR_TEST_MODE == 3）----------
  * 目的：标定 SEARCH_SPIN_MS（搜索阶段「原地转扫一整圈」的时长）。
  * 转速必须和搜索阶段完全一致（两轮反向 ±700），标定出来的圈速才有意义。
  * 用法：烧进去 → 蜂鸣器短鸣一声开始转 → 转满 TEST_SPIN_MS 自动停 + 长鸣
  *       → 数这 10s 里车转了几圈 → 一圈时间 = 10s ÷ 圈数
  *       → 把结果填回 SEARCH_SPIN_MS（填「转满一圈的毫秒数」）。 */
#define TEST_SPIN_SPEED     700     /* 两轮反向 ±700，与 SEARCH_SPIN_SPEED 一致 */
#define TEST_SPIN_MS        10000   /* 持续转 10s */
#define TEST_SPIN_READY_MS  2000    /* 上电后等 2s 再转：留时间摆正车、放开手 */
#define TEST_SPIN_TICK_MS   250     /* LED 流水节拍，仅用于确认程序在跑 */

/* ---------- 内轮反转自检（CAR_TEST_MODE == 4）----------
  * 排查「循迹时内轮不反转」：先确认两轮能否反向，再看低占空比能不能起转。
  * 电机在低占空比下有起转死区（之前 2kHz 时出现过「只嗡不转」），而蛇形档的
  * 内轮反转量只有 SERP_INNER_REV_MAX 250（25%），很可能就卡在死区里转不起来。
  * 步骤（每步之间停 1s，LED 亮第 n 颗表示第 n 步）：
  *   1 左 +800 / 右 -800   → 原地右转，两轮都应转
  *   2 左 -800 / 右 +800   → 原地左转，两轮都应转
  *   3 右 -250（25%）      → 只右轮后退，验证蛇形档的反转量能否起转
  *   4 右 -400（40%）      → 再高一档，找起转门限 */
#define TEST_REV_SPEED      800
#define TEST_REV_LOW1       250     /* 25%：蛇形档当前反转上限 */
#define TEST_REV_LOW2       400     /* 40% */
#define TEST_REV_STEP_MS    2000    /* 每步转 2s */
#define TEST_REV_PAUSE_MS   1000    /* 步间停 1s */

/* ---------- 反转死区门限扫描（CAR_TEST_MODE == 5）----------
  * 用户实测：占空比低于 800（80%）电机停转。这里逐档扫一遍确认真实门限，
  * 同时验证「时间切片」补偿（REV_DUTY_MIN 幅值 + 占空比调平均）确实能转。
  * 每档 2s、档间隔 1s，LED 亮第 n 颗表示第 n 档（超过 4 颗循环）。
  *   档 1  右 -300   档 2  右 -500   档 3  右 -700   档 4  右 -800
  *   档 5  右 -850   档 6  右 -1000
  *   档 7  切片：平均 250（850 幅值 × 3/8 拍）→ 应该「一顿一顿」地后退
  *   档 8  切片：平均 500（850 幅值 × 5/8 拍）→ 后退更连贯 */
#define TEST_DZ_STEP_MS     2000
#define TEST_DZ_PAUSE_MS    1000
#define TEST_DZ_SLICE_CYC   8       /* 与 REV_SLICE_CYC 一致 */

/* ---------- 前进门限扫描（CAR_TEST_MODE == 6）----------
  * 反转实测 700 起转（300/500 不转）。前进方向门限未知，但慢速档 380~580 很可能
  * 整档落在死区里 —— 那样「降速」就是假的，车在缝隙/横线/蛇形里其实是停着等。
  * 档 1~6：两轮同向前进 300/500/700/800/850/1000，看哪一档开始转。
  * 档 7~8：切片补偿（850 幅值 × 3/8、5/8 拍），验证前进切片也成立。
  * LED 亮第 n 颗 = 第 n 档（n>4 循环）；每档 2s，档间隔 1s。 */
#define TEST_FD_STEP_MS     2000
#define TEST_FD_PAUSE_MS    1000
/* ============================================================== */

#if CAR_TEST_MODE == 0
/* 偏差 / 类别 */
#define E_NONE              99      /* 该读数无法给出偏差 */
#define S_LINE              0       /* 有线且可算偏差 */
#define S_NONE              1       /* 000 三路全白：缝隙盲区或真丢线 */
#define S_CROSS             2       /* 111 三路全黑：直角弯前横线 / 终点厚带 */
#define S_EDGE              3       /* 101 两侧压线：岔口或横线边缘 */

typedef struct {
    int8_t  e;      /* 偏差：线偏右为正，-2..+2；E_NONE = 无 */
    uint8_t kind;   /* S_LINE / S_NONE / S_CROSS / S_EDGE */
} sense_t;

/* 查表：idx = (L<<2)|(C<<1)|R，即 Track_Read() 的返回值 */
static const sense_t SENSE_TAB[8] = {
    /* 000 全白  */ {  E_NONE, S_NONE  },
    /* 001 线在右 */ {  2,      S_LINE  },
    /* 010 正中   */ {  0,      S_LINE  },
    /* 011 中右   */ {  1,      S_LINE  },
    /* 100 线在左 */ { -2,      S_LINE  },
    /* 101 两侧   */ {  E_NONE, S_EDGE  },
    /* 110 中左   */ { -1,      S_LINE  },
    /* 111 全黑   */ {  E_NONE, S_CROSS }
};

/* 状态 */
#define ST_TRACK            0
#define ST_GAP              1
#define ST_SEARCH           2
#define ST_CROSS            3
#define ST_EDGE             4
#define ST_STOP             5

typedef struct {
    uint8_t  state;        /* 当前状态 */
    uint16_t cnt;          /* 当前状态已持续周期数 */
    int8_t   last_e;       /* 最后一次有效偏差 -2..+2（5 档刻度等价于半格位置） */
    int8_t   last_dir;     /* 最近一次非零偏差方向：-1 左 / +1 右（上电默认右） */
    uint8_t  sharp_cnt;    /* |e|=2 已连续周期数 */
    uint8_t  soft_cnt;     /* 软着陆剩余周期数 */
    int8_t   spin_dir;     /* 搜索旋转方向，0 = 尚未确定 */
    uint16_t spin_cnt;     /* 单向已转周期数 */
    uint16_t rest_cnt;     /* 搜索超时后的短停周期数（★ 20:22 由 uint8_t 改 uint16_t：
                               1ms 帧下 MS2CYC(SEARCH_REST_MS 300)=300，uint8_t 装不下会溢出） */
    uint16_t stable_cnt;   /* 连续 010 周期数（判「稳定循迹」，用于线尾检测） */
    uint8_t  line_end;     /* 1 = 当前这轮 000 判定为线尾 / 折返角 */
    uint8_t  cross_suspect;/* 1 = 111 已满 CROSS_STOP_MS，疑似终点（等 CROSS_CONFIRM_MS 确认） */
    int8_t   cross_dir;    /* ★ 进入 111 时**锁存**的转向方向：转弯全程不变，
                               防止中间半压线读数（110/011）改写 last_dir 把方向翻掉 */
    uint16_t cross_hold;   /* ★ 退出 111 后剩余的「转向保持」周期数（见 CROSS_HOLD_MS） */
    uint16_t cross_cnt;    /* ★ **连续 111** 的周期数（终点两段式判定专用）。
                               不能用 g->cnt：转向保持期间状态仍是 ST_CROSS，
                               g->cnt 会把「已转出横线」的帧也算进去 → 必然误判终点 */
    uint8_t  search_phase; /* 搜索子阶段：0 = 原地转扫圈 / 1 = 前进摆头 */
    uint16_t phase_cnt;    /* 前进摆头已进行周期数 */
    uint16_t spin_limit;   /* 本轮阶段 A 原地转的周期上限（按丢线来源分档，见 SEARCH_SPIN_MS_*） */
#if CURVE_ADAPT_ENABLE
    uint16_t score;        /* 偏差活动度（漏积分器）：越大 = 弯越急 */
    uint8_t  flip_score;   /* 左右翻转分：越大 = 越像蛇形弯 */
    int8_t   last_sign;    /* 上一次非零偏差符号（0 = 还没有） */
    int16_t  base_l;       /* 当前基准左轮（已走斜坡） */
    int16_t  base_r;
#endif
} ctx_t;

/* ============================ 传感器层 ============================ */

/**
  * @brief  读三路红外，每路 SENSOR_VOTES 次多数表决
  * @retval idx = (L<<2)|(C<<1)|R，直接查 SENSE_TAB
  */
static uint8_t sense_read(void)
{
    uint8_t i, l = 0, c = 0, r = 0, half;

    for (i = 0; i < SENSOR_VOTES; i++)
    {
        l = (uint8_t)(l + Track_L());
        c = (uint8_t)(c + Track_C());
        r = (uint8_t)(r + Track_R());
    }
    half = (uint8_t)(SENSOR_VOTES / 2);            /* 过半才算 1 */

    return (uint8_t)(((l > half) ? 0x04 : 0x00) |
                     ((c > half) ? 0x02 : 0x00) |
                     ((r > half) ? 0x01 : 0x00));
}

/* ============================ 决策层 ============================ */

/* 内轮「平均反转量」请求：move_track() 写入，actuate() 用时间切片兑现。
 * 直接写负占空比会掉进死区转不动，所以这里只存「想要多少平均反转」。 */
static int16_t g_rev_l = 0;
static int16_t g_rev_r = 0;
static uint8_t g_rev_tick = 0;       /* 切片相位 0..REV_SLICE_CYC-1 */
/* 1 = 本周期跳过死区补偿。原地转路径（SPIN_SPEED 750 / SEARCH_SPIN_SPEED 700）
 * 幅值已实测可转，且 SEARCH_SPIN_MS 是按 700 标定的，切片会破坏标定 → 必须绕过 */
static uint8_t g_dz_bypass = 0;

static int16_t clamp_speed(int16_t v)
{
    if (v < -MOTOR_TIM_PWM_MAX) return (int16_t)(-MOTOR_TIM_PWM_MAX);
    if (v >  MOTOR_TIM_PWM_MAX) return  MOTOR_TIM_PWM_MAX;
    return v;
}

#if CURVE_ADAPT_ENABLE
/**
  * @brief  曲率自适应：按「偏差活动度 + 左右翻转频率」选基准速度
  *         降速立即生效，回升走斜坡；结果写回 g->base_l / g->base_r
  */
static void adapt_update(ctx_t *g, int8_t e)
{
    int16_t  target_l, target_r;
    uint16_t act;
    uint8_t  ae = (uint8_t)((e < 0) ? -e : e);

    /* 漏积分器：有偏差就涨，回正后按 31/32 缓慢衰减（保持约 270ms 的记忆） */
    g->score = (uint16_t)(g->score - (g->score >> ADAPT_SCORE_SHIFT)
                          + (uint16_t)(ADAPT_SCORE_STEP * ae));

    /* 左右翻转 = 蛇形弯特征 */
    if (e != 0)
    {
        int8_t sign = (int8_t)((e > 0) ? 1 : -1);
        if (g->last_sign != 0 && sign != g->last_sign)
        {
            uint16_t f = (uint16_t)(g->flip_score + ADAPT_FLIP_STEP);
            g->flip_score = (uint8_t)((f > 255) ? 255 : f);
        }
        g->last_sign = sign;
    }
    if (g->flip_score > 0) g->flip_score--;

    act = g->score;

    if (g->flip_score >= ADAPT_FLIP_THR)
    {
        target_l = SERP_LEFT;    target_r = SERP_RIGHT;     /* 蛇形档：左右来回翻 */
    }
    else if (act >= ADAPT_THR_SLOW)
    {
        target_l = SLOW_LEFT;    target_r = SLOW_RIGHT;     /* 慢速档：持续偏差 */
    }
    else if (act >= ADAPT_THR_MID)
    {
        target_l = ADAPT_MID_LEFT; target_r = ADAPT_MID_RIGHT;   /* 中速档：进弯 */
    }
    else
    {
        target_l = BASE_LEFT;    target_r = BASE_RIGHT;     /* 直道：满速 */
    }

    /* 降速立即生效；回升走斜坡，避免出弯瞬间满速 */
    g->base_l = (target_l < g->base_l) ? target_l
             : ((int16_t)(g->base_l + ADAPT_ACCEL_STEP) < target_l
                ? (int16_t)(g->base_l + ADAPT_ACCEL_STEP) : target_l);
    g->base_r = (target_r < g->base_r) ? target_r
             : ((int16_t)(g->base_r + ADAPT_ACCEL_STEP) < target_r
                ? (int16_t)(g->base_r + ADAPT_ACCEL_STEP) : target_r);
}
#endif /* CURVE_ADAPT_ENABLE */

/**
  * @brief  ST_TRACK：比例差速；急弯（|e|=2 持续 SHARP_HOLD_MS）→ 两轮反向原地转
  */
static void move_track(ctx_t *g, int8_t e, int16_t *left, int16_t *right)
{
    int16_t kp, lim;
    int16_t base_l = BASE_LEFT;
    int16_t base_r = BASE_RIGHT;
    uint16_t sharp_ms = SHARP_HOLD_MS_EFF;

#if CURVE_ADAPT_ENABLE
    adapt_update(g, e);
    base_l = g->base_l;
    base_r = g->base_r;
    /* 蛇形弯里原地转太猛会把车甩出去 → 先用差速顶 SERP_SHARP_MS */
    if (g->flip_score >= ADAPT_FLIP_THR) sharp_ms = SERP_SHARP_MS;
#endif

#if CURVE_ADAPT_ENABLE
    /* 1cm 线 / 1.75cm 间距：探头排与黑线夹角 θ 时，相邻探头的投影间距 = 1.75·cosθ。
       正常循迹（θ < 15°）投影间距仍 > 线宽，110/011 不会出现；
       一旦出现 e=±1，说明车身已歪了约 30° 以上 → 按急弯处理，别再等 */
    if (e != 0)
    {
        if (g->sharp_cnt < 255) g->sharp_cnt++;
    }
    else
    {
        g->sharp_cnt = 0;
    }
#else
    if (e == 2 || e == -2)
    {
        if (g->sharp_cnt < 255) g->sharp_cnt++;
    }
    else
    {
        g->sharp_cnt = 0;
    }
#endif

    if (g->sharp_cnt >= MS2CYC(sharp_ms))
    {
        /* 急弯：两轮反向 → 转弯半径≈0，探头原地扫向线所在侧。
         * ★ 幅值 750 已实测可转，且不参与死区切片（见 g_dz_bypass） */
        g_dz_bypass = 1;
        if (e > 0) { *left =  SPIN_SPEED; *right = -SPIN_SPEED; }   /* 线在右 → 右转 */
        else       { *left = -SPIN_SPEED; *right =  SPIN_SPEED; }   /* 线在左 → 左转 */
        return;
    }

    /* 缓弯 / 直行：比例差速；软着陆期 KP 减半 + 限速 */
    kp  = (g->soft_cnt > 0) ? (int16_t)(KP_TURN / 2) : (int16_t)KP_TURN;
    lim = (g->soft_cnt > 0) ? (int16_t)SOFT_MAX_SPEED : (int16_t)MOTOR_TIM_PWM_MAX;

    *left  = (int16_t)(base_l + kp * e);
    *right = (int16_t)(base_r - kp * e);

    if (*left  > lim) *left  = lim;
    if (*right > lim) *right = lim;

#if REVERSE_TURN_ENABLE
    {
        /* 内轮反转：外轮推 + 内轮反向拉 → 转弯半径随反转量近似线性减小。
         * ★ 死区：反转占空比 < 800 电机不转 → 反转量不能直接写进 CCR，
         *   改为记到 g_rev_l / g_rev_r（平均反转量），由 actuate() 做时间切片输出 */
        int16_t rev_gain = INNER_REVERSE_GAIN;
        int16_t rev_max  = INNER_REVERSE_MAX;
        int16_t rev, v;
        int8_t  ae = (int8_t)((e < 0) ? -e : e);

#if CURVE_ADAPT_ENABLE
        if (g->flip_score >= ADAPT_FLIP_THR)        /* 蛇形弯：反转量和上限都收小 */
        {
            rev_gain = SERP_REVERSE_GAIN;
            rev_max  = SERP_INNER_REV_MAX;
        }
#endif
        if (g->soft_cnt > 0) rev_gain = (int16_t)(rev_gain / 2);   /* 刚找回线别猛打 */

        rev = (int16_t)(rev_gain * ae);

        if (e > 0)                                  /* 线在右 → 右转 → 右轮是内轮 */
        {
            v = (int16_t)(*right - rev);
            if (v >= 0) { *right = v; }
            else
            {
                *right  = 0;
                g_rev_r = (int16_t)(-v);
                if (g_rev_r > rev_max) g_rev_r = rev_max;
            }
        }
        else if (e < 0)                             /* 线在左 → 左转 → 左轮是内轮 */
        {
            v = (int16_t)(*left - rev);
            if (v >= 0) { *left = v; }
            else
            {
                *left   = 0;
                g_rev_l = (int16_t)(-v);
                if (g_rev_l > rev_max) g_rev_l = rev_max;
            }
        }
    }
#else
    if (*left  < 0)   *left  = 0;      /* 旧行为：内轮只减速不反转 */
    if (*right < 0)   *right = 0;
#endif
}

/**
  * @brief  ST_GAP：短时 000（缝隙盲区）。按 last_e 外推 + 朝 last_dir 定向扫描
  *         扫描让探头横向扫过黑线，任一探头压到线立即回到 ST_TRACK
  *         ★ line_end = 1（稳定循迹后线突然消失 = 线尾 / 折返角）→ 立刻停车，不许再往前冲
  */
static void move_gap(ctx_t *g, int16_t *left, int16_t *right)
{
    uint8_t phase;
    int16_t hold, bias, wig;

#if LINE_END_ENABLE
    if (g->line_end)
    {
        *left  = 0;            /* 线在车后方，冲出去就找不回来了 */
        *right = 0;
        return;
    }
#endif

    phase = (uint8_t)(((g->cnt - 1) / MS2CYC(GAP_WIGGLE_MS)) & 1);
    hold  = (int16_t)g->last_e * (int16_t)SLOW_KP;      /* 延续上次的纠正趋势 */
    bias  = (int16_t)GAP_BIAS * g->last_dir;           /* 朝线所在侧偏置 */
    wig   = (phase == 0) ? (int16_t)GAP_WIGGLE_AMP * g->last_dir
                         : (int16_t)(-GAP_WIGGLE_AMP * g->last_dir);

    *left  = clamp_speed((int16_t)(SLOW_LEFT  + hold + bias + wig));
    *right = clamp_speed((int16_t)(SLOW_RIGHT - hold - bias - wig));
}

/**
  * @brief  ST_SEARCH：长时 000。★ 18:10 顺序反转，19:58 分档扫角，20:15 弃用摆头
  *         阶段 A（search_phase 0）：原地转，扫角由 spin_limit 决定（45° / 108° / 一整圈）
  *         阶段 B（search_phase 1）：★ 短距直行（不摆头）—— 覆盖原地转扫不到的前方远处。
  *              弃用摆头的原因：前进中左右扭会扎进横线/厚带，和 ST_CROSS 的转向抢方向。
  *         A 扫完 → 换向进 B；B 走完 → 回 A 并把扫角升到一整圈，直到 SEARCH_MAX_MS 超时重启。
  */
static void move_search(ctx_t *g, int16_t *left, int16_t *right)
{
    int8_t  dir = (g->last_dir != 0) ? g->last_dir : 1;

    if (g->search_phase == 0)
    {
        if (g->spin_dir == 0) g->spin_dir = dir;

        /* ★ 原地转幅值 700 已实测可转且 SEARCH_SPIN_MS 按它标定 → 跳过死区切片 */
        g_dz_bypass = 1;
        if (g->spin_dir > 0) { *left =  SEARCH_SPIN_SPEED; *right = -SEARCH_SPIN_SPEED; }
        else                 { *left = -SEARCH_SPIN_SPEED; *right =  SEARCH_SPIN_SPEED; }

        if (++g->spin_cnt >= g->spin_limit)             /* 本档扫完 → 换向 + 进短距直行 */
        {
            g->spin_dir     = (int8_t)(-g->spin_dir);
            g->spin_cnt     = 0;
            g->search_phase = 1;
            g->phase_cnt    = 0;
        }
        return;
    }

    /* 阶段 B：短距直行，不摆头（避免和 111 转向抢方向） */
    *left  = SEARCH_ADV_LEFT;
    *right = SEARCH_ADV_RIGHT;

    if (++g->phase_cnt >= MS2CYC(SEARCH_ADV_MS))               /* 走完 → 回去原地转 */
    {
        g->search_phase = 0;
        g->spin_cnt     = 0;
        g->phase_cnt    = 0;
        /* ★ 渐进升级：首轮小范围没找到，再回来一律扫一整圈 */
        g->spin_limit   = (uint16_t)MS2CYC(SEARCH_SPIN_MS_ANGLE);
    }
}

/**
  * @brief  ST_CROSS：111 三路全黑。★ 20:05 改为「延续上一个转弯方向」
  *         111 = 车头压在横线上，直角弯的线马上要在侧面 → 不该再慢速直行穿过去
  *         再回头搜索（绕远），而是直接按 last_dir 朝线所在侧转，直到灯变化为止。
  *         「灯的亮灭一旦变化就回到正常循环」由状态机天然保证：每周期 state_update()
  *         都按最新读数决定状态，111 一消失立刻转 ST_TRACK / ST_GAP / ST_SEARCH。
  *         · 直角弯：转向中探头排扫出横线边缘 → 读到线 → 直接进 ST_TRACK，零搜索
  *         · 终点厚带：转满 CROSS_STOP_MS 仍全黑 → ST_STOP（兜底仍在）
  *         ⚠ last_dir 是「最近一次非零偏差方向」：若车是直行(010)压上横线，
  *           last_dir 是历史值，方向可能猜错 → 猜错时转满 500ms 判终点停车。
  */
static void move_cross(ctx_t *g, int16_t *left, int16_t *right)
{
    /* ★ 20:35：用**进入 111 时锁存**的 cross_dir，不用 last_dir。
     *   last_dir 会被转弯途中的半压线读数（110→e=-1、011→e=+1）改写，
     *   方向可能在转弯中途被翻转 —— 这就是「不一直维持原方向」的另一半原因。 */
    int8_t dir = (g->cross_dir != 0) ? g->cross_dir
                                      : ((g->last_dir != 0) ? g->last_dir : 1);

    if (dir > 0)                    /* 线在右 → 右转 → 右轮是内轮 */
    {
        *left  = CROSS_TURN_OUTER;
        *right = 0;
        g_rev_r = CROSS_TURN_REV;   /* 内轮反向拉：走 g_rev 机制，由 actuate 切片兑现 */
    }
    else                            /* 线在左 → 左转 → 左轮是内轮 */
    {
        *left  = 0;
        *right = CROSS_TURN_OUTER;
        g_rev_l = CROSS_TURN_REV;
    }
}

/**
  * @brief  ST_EDGE：101 两侧压线（岔口 / 横线边缘），按 last_dir 温和靠过去
  *         ★ 折返顶点处两段线靠得近也会短暂读到 101 → 前 EDGE_GRACE_MS 先直行，别靠线
  */
static void move_edge(ctx_t *g, int16_t *left, int16_t *right)
{
    int16_t bias;

    if (g->cnt <= MS2CYC(EDGE_GRACE_MS))
    {
        *left  = SLOW_LEFT;
        *right = SLOW_RIGHT;
        return;
    }

    bias = (int16_t)GAP_BIAS * g->last_dir;

    *left  = clamp_speed((int16_t)(SLOW_LEFT  + bias));
    *right = clamp_speed((int16_t)(SLOW_RIGHT - bias));
}

/**
  * @brief  状态转移：按读数类别决定下一状态
  */
static void state_update(ctx_t *g, const sense_t *s)
{
    uint8_t from = g->state;

#if !STOP_RECOVER
    if (from == ST_STOP)                 /* 终点停机后不再自动恢复 */
    {
        g->cnt++;
        return;
    }
#endif

    /* ★ 20:35 转向保持：已退出 111 但仍在 CROSS_HOLD_MS 窗口内。
     *   探头排是**一点点**转出横线的，中间必然出现 110/011/101/000 抖动帧；
     *   若照常转移，下一帧 000 就掉进 ST_GAP 被 GAP_WIGGLE 摆头接管 → 方向丢失。
     *   所以：只要读数不是「正中压线 010」，就原地保持 ST_CROSS 继续按锁存方向转。 */
    if (from == ST_CROSS && s->kind != S_CROSS && g->cross_hold > 0)
    {
        if (s->kind == S_LINE && s->e == 0)
        {
            g->cross_hold = 0;                 /* 010 正中压线 = 真转到线上了 → 放行回循迹 */
        }
        else
        {
            g->cross_hold--;
            g->cross_cnt  = 0;                 /* 111 已断 → 终点计时清零 */
            g->cross_suspect = 0;
            g->cnt++;
            return;                            /* 状态维持 ST_CROSS，move_cross 继续按 cross_dir 转 */
        }
    }

    switch (s->kind)
    {
    case S_LINE:
        g->state = ST_TRACK;
        break;

    case S_NONE:
        if (from == ST_CROSS)
        {
            /* 转向保持已用完仍无线：线在侧面（直角弯）→ 搜索，扫 ~108°。
             * ★ spin_dir 直接继承 cross_dir：接着原来的转向继续转，不要重新猜方向 */
            g->state      = ST_SEARCH;
            g->cnt        = 0;
            g->spin_dir   = (g->cross_dir != 0) ? g->cross_dir : 0;
            g->spin_cnt   = 0;
            g->spin_limit = (uint16_t)MS2CYC(SEARCH_SPIN_MS_CROSS);
            g->cross_suspect = 0;
        }
        else if (from != ST_GAP && from != ST_SEARCH)
        {
            g->state = ST_GAP;
            g->cnt   = 0;
#if LINE_END_ENABLE
            /* 稳定循迹后线突然消失 → 判线尾 / 折返角（否则才算缝隙盲区） */
            g->line_end = (g->stable_cnt >= MS2CYC(LINE_END_STABLE_MS)) ? 1 : 0;
#endif
        }
        break;

    case S_CROSS:
        if (from != ST_CROSS)
        {
            g->state = ST_CROSS;
            g->cnt   = 0;
            /* ★ 锁存转向方向：整个 111 期间不再改，防止半压线读数把方向翻掉 */
            g->cross_dir = (g->last_dir != 0) ? g->last_dir : 1;
            g->cross_cnt = 0;
        }
        g->cross_hold = (uint16_t)MS2CYC(CROSS_HOLD_MS);  /* 每帧续期：111 抖动回来也能接上 */
        g->cross_cnt++;
        break;

    default:                /* S_EDGE */
        g->state = ST_EDGE;
        break;
    }

    /* 进入新状态时的收尾 */
    if (g->state != from)
    {
        /* ★ 20:35：只要离开 ST_CROSS，转向保持窗口和 111 计时一律作废 */
        if (from == ST_CROSS)
        {
            g->cross_hold = 0;
            g->cross_cnt  = 0;
        }

        if (g->state == ST_TRACK)
        {
            /* 从 000 / 111 / 101 找回线 → 软着陆，避免 KP 一压线就猛打又冲出去 */
            if (from == ST_GAP || from == ST_SEARCH || from == ST_CROSS)
                g->soft_cnt = (uint8_t)MS2CYC(SOFT_HOLD_MS);
            g->sharp_cnt = 0;
            g->line_end  = 0;
            g->cross_suspect = 0;          /* 转出 111 → 疑似终点作废 */
        }
        else if (g->state == ST_SEARCH)
        {
            /* ★ 20:35：spin_dir 若已由 ST_CROSS 继承（cross_dir）就保留，别清零重猜 */
            if (from != ST_CROSS) g->spin_dir = 0;
            g->spin_cnt     = 0;
            g->rest_cnt     = 0;
            g->search_phase = 0;           /* 先原地转扫圈 */
            g->phase_cnt    = 0;
        }
        if (g->state != ST_TRACK && g->state != ST_SEARCH) g->cnt = 0;
    }

    g->cnt++;
}

/**
  * @brief  决策：读数 → 状态 → 左右轮目标速度
  */
static void decide(ctx_t *g, uint8_t idx, int16_t *left, int16_t *right)
{
    const sense_t *s = &SENSE_TAB[idx];

    state_update(g, s);

#if CURVE_ADAPT_ENABLE
    if (g->state != ST_TRACK)
    {
        /* 盲区 / 搜索 / 横线期间强制慢速档，找回线后从慢速斜坡回升 */
        g->base_l = SLOW_LEFT;
        g->base_r = SLOW_RIGHT;
        if (g->score < ADAPT_SCORE_FLOOR) g->score = ADAPT_SCORE_FLOOR;
    }
#endif

    switch (g->state)
    {
    case ST_TRACK:
        g->last_e = s->e;
        if (s->e != 0) g->last_dir = (s->e > 0) ? 1 : -1;   /* 记住线最近在哪侧 */
        /* 连续 010 计数：够久才算「稳定循迹」，线尾检测要用 */
        if (s->e == 0) { if (g->stable_cnt < 1000) g->stable_cnt++; }
        else           { g->stable_cnt = 0; }
        move_track(g, s->e, left, right);
        break;

    case ST_GAP:
        move_gap(g, left, right);
        {
            /* 线尾 / 折返角只等 LINE_END_MS 就升级（已经停车了）；缝隙盲区等满 GAP_HOLD_MS */
            uint16_t hold_ms = GAP_HOLD_MS;
#if LINE_END_ENABLE
            if (g->line_end) hold_ms = LINE_END_MS;
#endif
            if (g->cnt > MS2CYC(hold_ms))
            {
                g->state        = ST_SEARCH;
                g->cnt          = 0;
                g->spin_dir     = 0;
                g->spin_cnt     = 0;
                g->rest_cnt     = 0;
                g->search_phase = 0;
                g->phase_cnt    = 0;
                /* ★ 按来源分档：折返角（线在车后方）扫一整圈；普通弯道只扫 45° */
#if LINE_END_ENABLE
                g->spin_limit = (uint16_t)MS2CYC(g->line_end ? SEARCH_SPIN_MS_ANGLE
                                                             : SEARCH_SPIN_MS_NORMAL);
#else
                g->spin_limit = (uint16_t)MS2CYC(SEARCH_SPIN_MS_NORMAL);
#endif
            }
        }
        break;

    case ST_SEARCH:
        /* ★ 20:15：取消 probe_cnt 限时找线判终点 —— 直角弯退出 111 时只转了约 11°，
         *   离侧面 90° 的线还差 60~70°（≈600ms），限时必误判。终点只看 111 能否转出去。 */
        if (g->cnt > MS2CYC(SEARCH_MAX_MS))
        {
            /* 单轮搜索超时：短停后反向重启，绝不永久死停 */
            *left  = 0;
            *right = 0;
            if (++g->rest_cnt >= MS2CYC(SEARCH_REST_MS))
            {
                g->rest_cnt     = 0;
                g->cnt          = 0;
                g->search_phase = 0;                        /* 重新从原地转扫圈开始 */
                g->phase_cnt    = 0;
                g->spin_dir     = (g->spin_dir != 0) ? (int8_t)(-g->spin_dir) : 1;
                g->spin_cnt     = 0;
                g->spin_limit   = (uint16_t)MS2CYC(SEARCH_SPIN_MS_ANGLE);  /* 重启一律扫整圈 */
            }
        }
        else
        {
            move_search(g, left, right);
        }
        break;

    case ST_CROSS:
        move_cross(g, left, right);
        /* ★ 20:35：终点两段式判定改用 cross_cnt（**连续 111** 的帧数），不再用 g->cnt。
         *   原因：转向保持期间状态仍是 ST_CROSS，g->cnt 会把「已转出横线」的帧也算进去，
         *   直角弯必然被误判成终点厚带。cross_cnt 在 111 一断就清零。 */
        if (g->cross_cnt > MS2CYC(CROSS_STOP_MS))
        {
            g->cross_suspect = 1;
            if (g->cross_cnt > MS2CYC(CROSS_CONFIRM_MS))
            {
                g->state = ST_STOP;
            }
        }
        break;

    case ST_EDGE:
        move_edge(g, left, right);
        break;

    default:                /* ST_STOP */
        *left  = 0;
        *right = 0;
        break;
    }

    if (g->soft_cnt > 0) g->soft_cnt--;
}

/* ============================ 执行层 ============================ */

/**
  * @brief  死区补偿：把「想要的平均占空比」换算成时间切片输出
  *         电机低于死区不转，所以小幅值一律用固定幅值 duty_min 输出，
  *         用「一个切片周期里出力几拍」来调平均力矩。
  * @param  avg       想要的平均值（带符号，千分比）
  * @param  duty_min  切片用的固定幅值（必须高于实测死区）
  * @param  min_avg   平均量低于此值直接停转（避免无意义抖动）
  * @retval 本周期该写给电机的值（0 或 ±duty_min）
  */
static int16_t dz_slice(int16_t avg, int16_t duty_min, int16_t min_avg)
{
    uint16_t on;
    int16_t  mag = (int16_t)((avg < 0) ? -avg : avg);
    int16_t  sgn = (int16_t)((avg < 0) ? -1 : 1);

    if (mag < min_avg)  return 0;                  /* 太小：停转 */
    if (mag >= duty_min) return avg;               /* 本来就能转：原样输出 */

    /* on = mag / duty_min × REV_SLICE_CYC，四舍五入，夹到 1..REV_SLICE_CYC */
    on = (uint16_t)(((uint32_t)mag * REV_SLICE_CYC + (duty_min / 2)) / duty_min);
    if (on < 1)             on = 1;
    if (on > REV_SLICE_CYC) on = REV_SLICE_CYC;

    return (g_rev_tick < on) ? (int16_t)(sgn * duty_min) : 0;
}

/**
  * @brief  把决策结果下发给电机
  *         CTRL_MODE 0：直接写 CCR，由 TIM3 硬件持续输出
  *         CTRL_MODE 1：驱动一小段 → 停顿 → 下一周期再决策（一突一突）
  */
static void actuate(int16_t left, int16_t right)
{
#if REV_DEADZONE_COMP || FWD_DEADZONE_COMP
    if (!g_dz_bypass)
    {
#if REV_DEADZONE_COMP
        /* 内轮反转：move_track 已把反转需求记到 g_rev_*，这里兑现成切片 */
        if (g_rev_l > 0) left  = dz_slice((int16_t)(-g_rev_l), REV_DUTY_MIN, REV_MIN_AVG);
        if (g_rev_r > 0) right = dz_slice((int16_t)(-g_rev_r), REV_DUTY_MIN, REV_MIN_AVG);
#endif
#if FWD_DEADZONE_COMP
        /* 前进慢速档：低于死区时同样切片，别整档停转 */
        if (left  > 0) left  = dz_slice(left,  FWD_DUTY_MIN, FWD_MIN_AVG);
        if (right > 0) right = dz_slice(right, FWD_DUTY_MIN, FWD_MIN_AVG);
#endif
    }
    g_rev_l     = 0;
    g_rev_r     = 0;
    g_dz_bypass = 0;
    g_rev_tick  = (uint8_t)((g_rev_tick + 1) % REV_SLICE_CYC);
#endif

    MotorTimPwm_SetLeft(left);
    MotorTimPwm_SetRight(right);
}

/* ============================ 帧回调（TIM7 中断里调用） ============================ */

/* 控制状态放在文件级，中断回调直接访问 */
static ctx_t   g;
static uint8_t g_idx;
static int16_t g_left, g_right;

/**
  * @brief  TIM7 帧节拍回调：整个 sense → decide → actuate 都在中断里跑
  *         ★ 20:22 由主循环轮询改为中断驱动，节拍由硬件保证。
  *         ⚠ 回调里禁止调 Mdelay_Lib()（重配 SysTick + 阻塞，会拖乱节拍）。
  */
static void frame_cb(void)
{
    g_idx = sense_read();              /* 1. 采线（3 次多数表决） */
    decide(&g, g_idx, &g_left, &g_right);   /* 2. 状态机决策 */
    actuate(g_left, g_right);          /* 3. 下发电机 */
}

#endif /* CAR_TEST_MODE == 0 */

int main(void)
{
#if CAR_TEST_MODE == 1
    /* ==================== 电机自检：前进 / 后退（车要架空） ==================== */
    MotorTimPwm_Init();

    while (1)
    {
        MotorTimPwm_SetLeft (TEST_SPEED);  MotorTimPwm_SetRight( TEST_SPEED);  /* 前进 */
        Mdelay_Lib(TEST_RUN_MS);

        MotorTimPwm_Stop();                                                     /* 停 */
        Mdelay_Lib(TEST_PAUSE_MS);

        MotorTimPwm_SetLeft (-TEST_SPEED); MotorTimPwm_SetRight(-TEST_SPEED);  /* 后退 */
        Mdelay_Lib(TEST_RUN_MS);

        MotorTimPwm_Stop();
        Mdelay_Lib(TEST_PAUSE_MS);
    }
#elif CAR_TEST_MODE == 2
    /* ============ 占空比阶梯诊断：100% → 50% → 20%（都前进，车要架空） ============ */
    MotorTimPwm_Init();

    while (1)
    {
        MotorTimPwm_SetLeft(1000); MotorTimPwm_SetRight(1000);
        Mdelay_Lib(2000);
        MotorTimPwm_Stop();     Mdelay_Lib(1000);

        MotorTimPwm_SetLeft(500);  MotorTimPwm_SetRight(500);
        Mdelay_Lib(2000);
        MotorTimPwm_Stop();     Mdelay_Lib(1000);

        MotorTimPwm_SetLeft(200);  MotorTimPwm_SetRight(200);
        Mdelay_Lib(2000);
        MotorTimPwm_Stop();     Mdelay_Lib(1000);
    }
#elif CAR_TEST_MODE == 3
    /* ====== 原地转一圈标定：两轮反向持续转 TEST_SPIN_MS（架空或放地上都行） ======
     * 蜂鸣器短鸣 = 开始；LED 流水 = 正在转；长鸣 + 四灯全亮 = 结束。
     * 数这 10s 转了几圈 → 一圈耗时 = 10s ÷ 圈数 → 填回 SEARCH_SPIN_MS。 */
    MotorTimPwm_Init();
    LED_Init();
    BEEP_Init();

    MotorTimPwm_Stop();
    LED_AllOff();
    Mdelay_Lib(TEST_SPIN_READY_MS);            /* 2s 准备：摆正车、松手 */

    BEEP_On();  Mdelay_Lib(200);  BEEP_Off();  /* 短鸣 = 开始转 */

    MotorTimPwm_SetLeft ( TEST_SPIN_SPEED);     /* 两轮反向 → 原地转 */
    MotorTimPwm_SetRight(-TEST_SPIN_SPEED);

    {
        uint16_t ticks = (uint16_t)(TEST_SPIN_MS / TEST_SPIN_TICK_MS);
        uint16_t i;
        for (i = 0; i < ticks; i++)
        {
            LED_AllOff();
            LED_On((uint8_t)(i & 0x03));        /* 流水灯，确认程序在跑 */
            Mdelay_Lib(TEST_SPIN_TICK_MS);
        }
    }

    MotorTimPwm_Stop();
    BEEP_On();  Mdelay_Lib(1000);  BEEP_Off(); /* 长鸣 = 结束 */
    LED_AllOn();

    while (1)                                    /* 结束后一直停着，别再动 */
    {
        MotorTimPwm_Stop();
        Mdelay_Lib(100);
    }
#elif CAR_TEST_MODE == 4
    /* ====== 内轮反转自检（架空）======
     * 排查「循迹时内轮不反转」。每步之间停 1s，LED 亮第 n 颗 = 第 n 步。
     *   1 左 +800 / 右 -800  → 原地右转，两轮都该转
     *   2 左 -800 / 右 +800  → 原地左转，两轮都该转
     *   3 右 -250（25%）     → 只右轮后退，验证蛇形档反转量能否起转
     *   4 右 -400（40%）     → 再高一档，找起转门限
     * 重点看第 3 步：右轮若只是「嗡嗡响不转」，说明 25% 落在电机起转死区里。 */
    MotorTimPwm_Init();
    LED_Init();
    BEEP_Init();
    LED_AllOff();
    Mdelay_Lib(2000);                              /* 准备：架空、摆正 */

    /* 步骤 1：原地右转 */
    BEEP_On(); Mdelay_Lib(150); BEEP_Off();
    LED_AllOff(); LED_On(LED_D1);
    MotorTimPwm_SetLeft ( TEST_REV_SPEED);
    MotorTimPwm_SetRight(-TEST_REV_SPEED);
    Mdelay_Lib(TEST_REV_STEP_MS);
    MotorTimPwm_Stop();     Mdelay_Lib(TEST_REV_PAUSE_MS);

    /* 步骤 2：原地左转 */
    BEEP_On(); Mdelay_Lib(150); BEEP_Off();
    LED_AllOff(); LED_On(LED_D2);
    MotorTimPwm_SetLeft (-TEST_REV_SPEED);
    MotorTimPwm_SetRight( TEST_REV_SPEED);
    Mdelay_Lib(TEST_REV_STEP_MS);
    MotorTimPwm_Stop();     Mdelay_Lib(TEST_REV_PAUSE_MS);

    /* 步骤 3：只右轮后退 25%（蛇形档当前反转上限） */
    BEEP_On(); Mdelay_Lib(150); BEEP_Off();
    LED_AllOff(); LED_On(LED_D3);
    MotorTimPwm_SetLeft (0);
    MotorTimPwm_SetRight(-TEST_REV_LOW1);
    Mdelay_Lib(TEST_REV_STEP_MS);
    MotorTimPwm_Stop();     Mdelay_Lib(TEST_REV_PAUSE_MS);

    /* 步骤 4：只右轮后退 40% */
    BEEP_On(); Mdelay_Lib(150); BEEP_Off();
    LED_AllOff(); LED_On(LED_D4);
    MotorTimPwm_SetLeft (0);
    MotorTimPwm_SetRight(-TEST_REV_LOW2);
    Mdelay_Lib(TEST_REV_STEP_MS);
    MotorTimPwm_Stop();

    BEEP_On(); Mdelay_Lib(1000); BEEP_Off();       /* 长鸣 = 结束 */
    LED_AllOn();

    while (1)
    {
        MotorTimPwm_Stop();
        Mdelay_Lib(100);
    }
#elif CAR_TEST_MODE == 5
    /* ====== 反转死区门限扫描（架空）======
     * 档 1~6：右轮单独反转，占空比 300 → 1000 逐档加，看哪一档开始转。
     * 档 7~8：时间切片补偿（固定 850 幅值 + 拍数调平均），验证小幅值平均量也能转。
     * LED 亮第 n 颗 = 第 n 档（n>4 时循环）；每档 2s，档间隔 1s。 */
    MotorTimPwm_Init();
    LED_Init();
    BEEP_Init();
    LED_AllOff();
    Mdelay_Lib(2000);                              /* 准备：架空、摆正 */
    {
        static const int16_t dz_step[6] = { 300, 500, 700, 800, 850, 1000 };
        uint8_t step;

        for (step = 0; step < 6; step++)
        {
            BEEP_On(); Mdelay_Lib(150); BEEP_Off();
            LED_AllOff(); LED_On((uint8_t)(step & 0x03));
            MotorTimPwm_SetLeft (0);
            MotorTimPwm_SetRight(-dz_step[step]);
            Mdelay_Lib(TEST_DZ_STEP_MS);
            MotorTimPwm_Stop(); Mdelay_Lib(TEST_DZ_PAUSE_MS);
        }

        /* 档 7 / 8：时间切片 */
        for (step = 0; step < 2; step++)
        {
            uint16_t on = (step == 0) ? 3 : 5;      /* 平均 250 / 500 → 3/8 拍、5/8 拍 */
            uint16_t t;
            uint16_t ticks = (uint16_t)(TEST_DZ_STEP_MS / FRAME_MS);

            BEEP_On(); Mdelay_Lib(150); BEEP_Off();
            LED_AllOff(); LED_On((uint8_t)(step & 0x03));

            for (t = 0; t < ticks; t++)
            {
                MotorTimPwm_SetLeft (0);
                MotorTimPwm_SetRight(((t % TEST_DZ_SLICE_CYC) < on) ? -850 : 0);
                Mdelay_Lib(FRAME_MS);
            }
            MotorTimPwm_Stop(); Mdelay_Lib(TEST_DZ_PAUSE_MS);
        }
    }

    BEEP_On(); Mdelay_Lib(1000); BEEP_Off();       /* 长鸣 = 结束 */
    LED_AllOn();

    while (1)
    {
        MotorTimPwm_Stop();
        Mdelay_Lib(100);
    }
#elif CAR_TEST_MODE == 6
    /* ====== 前进门限扫描（架空）======
     * 档 1~6：两轮同向前进 300 → 1000 逐档加，看哪一档开始转。
     * 档 7~8：850 幅值切片 3/8、5/8 拍，验证前进切片也成立。 */
    MotorTimPwm_Init();
    LED_Init();
    BEEP_Init();
    LED_AllOff();
    Mdelay_Lib(2000);                              /* 准备：架空、摆正 */
    {
        static const int16_t fd_step[6] = { 300, 500, 700, 800, 850, 1000 };
        uint8_t step;

        for (step = 0; step < 6; step++)
        {
            BEEP_On(); Mdelay_Lib(150); BEEP_Off();
            LED_AllOff(); LED_On((uint8_t)(step & 0x03));
            MotorTimPwm_SetLeft ( fd_step[step]);
            MotorTimPwm_SetRight( fd_step[step]);
            Mdelay_Lib(TEST_FD_STEP_MS);
            MotorTimPwm_Stop(); Mdelay_Lib(TEST_FD_PAUSE_MS);
        }

        /* 档 7 / 8：时间切片 */
        for (step = 0; step < 2; step++)
        {
            uint16_t on = (step == 0) ? 3 : 5;      /* 平均 250 / 500 */
            uint16_t t;
            uint16_t ticks = (uint16_t)(TEST_FD_STEP_MS / FRAME_MS);

            BEEP_On(); Mdelay_Lib(150); BEEP_Off();
            LED_AllOff(); LED_On((uint8_t)(step & 0x03));

            for (t = 0; t < ticks; t++)
            {
                int16_t v = ((t % TEST_DZ_SLICE_CYC) < on) ? 850 : 0;
                MotorTimPwm_SetLeft (v);
                MotorTimPwm_SetRight(v);
                Mdelay_Lib(FRAME_MS);
            }
            MotorTimPwm_Stop(); Mdelay_Lib(TEST_FD_PAUSE_MS);
        }
    }

    BEEP_On(); Mdelay_Lib(1000); BEEP_Off();       /* 长鸣 = 结束 */
    LED_AllOn();

    while (1)
    {
        MotorTimPwm_Stop();
        Mdelay_Lib(100);
    }
#else
    /* ==================== 正式循迹 ==================== */
    g.state     = ST_TRACK;
    g.cnt       = 0;
    g.last_e    = 0;
    g.last_dir  = 1;            /* 上电全白时默认先往右找 */
    g.sharp_cnt = 0;
    g.soft_cnt  = 0;
    g.spin_dir  = 0;
    g.spin_cnt  = 0;
    g.rest_cnt  = 0;
    g.stable_cnt   = 0;
    g.line_end     = 0;
    g.cross_suspect = 0;
    g.cross_dir     = 0;           /* 首次进 111 时由 last_dir 锁存 */
    g.cross_hold    = 0;
    g.cross_cnt     = 0;
    g.search_phase = 0;
    g.phase_cnt    = 0;
    g.spin_limit   = (uint16_t)MS2CYC(SEARCH_SPIN_MS_ANGLE);
#if CURVE_ADAPT_ENABLE
    g.score      = 0;
    g.flip_score = 0;
    g.last_sign  = 0;
    g.base_l     = BASE_LEFT;
    g.base_r     = BASE_RIGHT;
#endif

    MotorTimPwm_Init();         /* TIM3 四路 PWM，初始 0（停） */
    Track_Init();               /* PB6/PE5/PE6 浮空输入 */

    /* ★ 20:22 控制循环搬进 TIM7 中断：帧节拍由硬件保证，不被主循环其它代码拖乱 */
    TimerCtrl_Init(FRAME_MS);           /* TIM7，1ms 一拍 */
    TimerCtrl_SetCallback(frame_cb);    /* 每拍执行一次 sense → decide → actuate */

    while (1)
    {
        /* 控制全在中断里；主循环空转。
         * ⚠ 运行期间禁止调 Mdelay_Lib()：它会重配 SysTick 并阻塞等待，
         *   既拖乱节拍又和中断抢时基。自检模式不受影响（它们不注册回调）。 */
    }
#endif
}
