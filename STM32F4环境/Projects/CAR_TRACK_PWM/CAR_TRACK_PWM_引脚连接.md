# CAR_TRACK_PWM 循迹小车 · 引脚连接说明

> 自包含文档，可直接转发给其他 AI / 同学。
> 适用工程：`Projects/CAR_TRACK_PWM`（TIM3 硬件 PWM 循迹）；`Projects/CAR_TRACK_PID` 接线完全相同。
> 更新：2026-12-17。更完整的板级资料见 `STM32F4环境/GEC-M4_硬件速查.md`，本表只保留本工程用到的部分。

---

## 0. 平台与前提

| 项 | 内容 |
|---|---|
| 开发板 | 粤嵌 GEC-M4 |
| MCU | STM32F407ZET6（LQFP144），系统时钟 168MHz（HSE 8MHz） |
| 软件 | SPL 标准外设库 + Keil µVision（ARMCC V5.06u5），非 Makefile |
| 定时器时钟 | TIM3 挂 APB1，定时器时钟 **84MHz** |
| 电机驱动 | YL-86 两路，6P 排针 `B-1A B-2A GND VCC A-1A A-1B`，4P 绿端子接两个直流电机 |
| 循迹模块 | 3 路红外对管，5P 排针丝印 `VCC L C R GND` |
| 下载 | CH340 串口 ISP（**COM9**），板上无 ST-Link |

**P8 Camera 排针规则（最容易错）**：**1 = VDD3V3、2 = GND 是电源，信号从 3 脚起**。课件里的 "Camera n" 就是 P8 第 n 脚，没有偏移。

---

## 1. 电机接线（本工程，P8-8 ~ 11）

YL-86 的 4 个输入脚**低电平有效**：该脚被拉低 → 对应方向转；高电平或悬空 → 不动作。同轮两脚都高 = 停，**两脚都低禁止**（同时导通）。

| P8 脚 | 网络标号 | MCU 引脚 | TIM3 通道 | YL-86 排针 | 拉低时动作 |
|---|---|---|---|---|---|
| 8 | DCMI_D0 | **PC6** | CH1 | **B-2A** | 左轮 **前进** |
| 9 | DCMI_D1 | **PC7** | CH2 | **B-1A** | 左轮 **后退** |
| 10 | DCMI_D2 | **PC8** | CH3 | **A-1B** | 右轮 **前进** |
| 11 | DCMI_D3 | **PC9** | CH4 | **A-1A** | 右轮 **后退** |

GPIO 配置：`GPIO_Mode_AF` + `GPIO_PinAFConfig(..., GPIO_AF_TIM3)`（AF2）、推挽、上拉、50MHz。

PWM 参数（`Libraries/HARDWARE/motor_pwm_tim.c`）：

```
PSC = 84 - 1     84MHz / 84  = 1MHz 计数
ARR = 1000 - 1   1MHz / 1000 = 1kHz（周期 1ms，分辨率 0.1%）
TIM_OCMode_PWM1 + TIM_OCPolarity_Low
```

`TIM_OCPolarity_Low` 意味着 **CCR = 该方向脚"拉低"的占比**：`CCR=0` → 引脚恒高（不动作），`CCR=1000` → 恒低（全速）。四通道都开了 CCR 预装载，更新无毛刺。

对外 API（`motor_pwm_tim.h`）：`MotorTimPwm_SetLeft / SetRight(int16_t -1000 ~ +1000)`，**正值前进、负值后退、0 停**；`MotorTimPwm_Stop()` 四路 CCR 清零。

---

## 2. 红外循迹接线（P8-13 ~ 15）

模块 5P 丝印 `VCC L C R GND`；L/C/R 接 MCU **浮空输入**（`GPIO_PuPd_NOPULL`，模块 OUT 是推挽驱动，不需要板内上下拉）。

| 探头 | 模块脚 | P8 脚 | 网络标号 | MCU 引脚 | 代码宏 |
|---|---|---|---|---|---|
| L | L | 13 | DCMI_D5 | **PB6** | `TRACK_L_PORT/PIN` |
| C | C | 14 | DCMI_D6 | **PE5** | `TRACK_C_PORT/PIN` |
| R | R | 15 | DCMI_D7 | **PE6** | `TRACK_R_PORT/PIN` |

**电平约定（极易搞反）**：

| 探头对着 | 反射 | OUT | 模块对应 LED | 代码读数 |
|---|---|---|---|---|
| **黑线** | 无 | **1** | **灭** | `1` |
| **白底** | 有 | **0** | **亮** | `0` |

所以"**三颗灯全亮**"= `l/c/r = 000` = 三路全在白底 = **没有探头检测到黑线**（丢线 / 探头缝隙盲区），不是全黑。校准方法：压在黑线上拧电位器让对应 LED 熄灭，离开黑线 LED 亮。

判线表（1 = 该探头正对黑线）：

| l c r | 含义 | 处理 |
|---|---|---|
| `010` | 正压中线 | 直行 |
| `011` / `001` | 线偏右 | 右修 |
| `110` / `100` | 线偏左 | 左修 |
| `000` | 全白，没检测到黑线 | 四层分级找线（见第 6 节） |
| `101` | 两侧压线 | 按记忆侧温和靠线 |
| `111` | 全黑（横线/终点） | 停车 |

---

## 3. 电源与烧录

| 连接 | 说明 |
|---|---|
| YL-86 VCC → 3V3/5V，GND → GND | **必须与开发板共地** |
| 红外 VCC → 3V3/5V，GND → GND | **必须与开发板共地** |
| P8-1 / P8-2 | 板子给出的 VDD3V3 / GND，可就近取电 |

串口 ISP 流程：BOOT0→3V3、BOOT1→GND → 按 RESET → 烧录 hex → BOOT0=0、BOOT1=0 → 再按 RESET。
串口参数 **115200 8E1**（Bootloader 固定偶校验）；CH340 的 DTR#/RTS# 悬空，FlyMcu 需勾"不使用 RTS 和 DTR"，无法软件自动进 ISP。

---

## 4. P8 Camera 全 18 脚（核对用）

| 脚 | 网络 | GPIO | 脚 | 网络 | GPIO |
|---|---|---|---|---|---|
| 1 | VDD3V3（电源） | — | 2 | GND（电源） | — |
| 3 | DCMI_VSYNC | PB7 | 4 | DCMI_SCL | PD6 |
| 5 | DCMI_HREF | PA4 | 6 | DCMI_SDA | PD7 |
| 7 | DCMI_RESET | 待查 | 8 | DCMI_D0 | PC6 |
| 9 | DCMI_D1 | PC7 | 10 | DCMI_D2 | PC8 |
| 11 | DCMI_D3 | PC9 | 12 | DCMI_D4 | 待查 |
| 13 | DCMI_D5 | PB6 | 14 | DCMI_D6 | PE5 |
| 15 | DCMI_D7 | PE6 | 16 | DCMI_PCLK | 待查 |
| 17 | DCMI_XCLK | PA8 | 18 | DCMI_PWDN | 待查 |

> 1/2 脚曾一度被误当成 VSYNC/SCL（整体错一行），现已按原理图截图修正。

---

## 5. 两个必须知道的坑

1. **上电误转**：STM32 复位后 GPIO 是浮空输入、ODR=0，YL-86 低有效会把浮空当"低"，右轮可能一上电就前转。代码解法：`MotorTimPwm_Init()` 里**先 `GPIO_SetBits(GPIOC, PC6~PC9)` 预置 ODR=1，再 `GPIO_PinAFConfig` + `GPIO_Init` 切 AF**，初始 CCR 全 0。若要复位瞬间也绝对不动，可在 4 根控制线上各加 10K 上拉到 3V3。
2. **历史接线别混**：旧工程 `CAR_TRACK` / `CAR_TRACK_FAST` 用 P8-3/4/5/6 做软件 PWM（PB7=B-1A 左后、PD6=B-2A 左前、PA4=A-1A 右后、PD7=A-1B 右前）。因 PA4/PD6/PD7 在 F407 无定时器复用，硬件 PWM 工程才改接 P8-8~11。**换工程时旧 4 根线要拔掉重接**。另课件《Day3》把 B-1A 写成"左轮正转"是错的，实测 B-1A = 左轮后退。

板载 LED（PF9/PF10/PE13/PE14，低亮）、按键（PA0/PE2/PE3/PE4，按下低）、蜂鸣器（PF8，高响）在本工程中**均未使用**。

---

## 6. 当前控制参数（便于理解代码，非接线）

`Projects/CAR_TRACK_PWM/src/main.c`（**2026-12-17 重构版**）：

- 架构：传感器查表解码 `SENSE_TAB[Track_Read()]` → 6 状态显式状态机 → 执行器（连续 PWM / 脉冲步进共用决策层）
- 基础：`BASE_LEFT 900 / BASE_RIGHT 1000`（实测左 90%、右 100% 才跑直线）、`KP_TURN 400`、周期 `FRAME_MS 10`
- 偏差 `e`（线偏右为正）：`010`=0、`011`=+1、`001`=+2、`110`=-1、`100`=-2；`left = 900 + KP*e`、`right = 1000 - KP*e`
- 6 个状态：
  - `ST_TRACK` 比例差速；`|e|=2` 持续 `SHARP_HOLD_MS 80` → **两轮反向原地转**（`SPIN_SPEED 750`，转弯半径≈0）
  - `ST_GAP` 短时 `000`（缝隙盲区，`GAP_HOLD_MS 400`）：按 `last_e` 外推 + 朝 `last_dir` 定向扫描（`GAP_WIGGLE_AMP 320` / `GAP_WIGGLE_MS 50` / `GAP_BIAS 200`）
  - `ST_SEARCH` 长时 `000`：前进摆头 2s → 原地转摆头（单向 600ms 反向）→ 单轮 6s 后短停反向重启，不永久死停
  - `ST_CROSS` `111`（三路全黑）：慢速 `380/420` + 微摆头 `CROSS_WIGGLE_AMP 150`；判终点两条：① `111` 持续 `CROSS_STOP_MS 500` 仍全黑 → 停；② 穿过横线后摆头搜索 `CROSS_PROBE_MS 2500` 仍无线 → 停（直角弯前横线后面有线，一定能搜到）
  - `ST_EDGE` `101` 两侧压线：按 `last_dir` 温和靠线
  - `ST_STOP` 终点停机（`STOP_RECOVER 1` 可改为压到线就恢复，调试用）
- 记忆只剩 `last_e`（最后有效偏差，5 档刻度等价半格位置）+ `last_dir`（最近非零方向），取代旧版 4 套变量
- 传感器每周期 `SENSOR_VOTES 3` 次多数表决；所有时间参数经 `MS2CYC()` 换算，脉冲模式自动适配
- 开关：`CAR_TEST_MODE`（0 正式 / 1 前进后退自检 / 2 占空比阶梯）、`CTRL_MODE`（0 连续 PWM / 1 脉冲步进"一突一突"）

当前 hex（`Objects/`）：`CAR_TRACK_PWM.hex`（默认连续 PWM，Code=3716）、`CAR_TRACK_PWM_PULSE.hex`（脉冲步进，Code=3704）、`CAR_TRACK_PWM_MOTOR_TEST.hex` / `CAR_TRACK_PWM_DUTY_TEST.hex`（自检）。
旧架构（12-17 重构前）的 hex 与源码备份在 `Objects/legacy/` 与 `backup/main_legacy_20261217.c`。

模块位置：`Libraries/HARDWARE/motor_pwm_tim.c/.h`、`track.c/.h`；延时 `Libraries/SYSTEM/delay.c/.h`。编译命令：
`D:/Keil_v5/UV4/UV4.exe -b <工程绝对路径>/CAR_TRACK_PWM.uvprojx -j0 -o <路径>/build.log`

---

## 7. 硬件层面的常见故障排查

- **压黑线时模块 LED 不灭**：优先查哑光黑胶带（别用反光胶带）、探头高度/距离、电位器灵敏度、环境阳光、供电与共地，不等于模块损坏。
- **三颗灯从头到尾一直亮（软件怎么找线都没用）**：黑线宽度小于相邻探头间距时，线会落在 L-C / C-R 缝隙里，三路数字量必然读 `000`。根治办法：把 L/R 探头往中间挪使间距 ≤ 黑线宽度、加宽黑胶带，或调电位器让相邻检测区重叠。
- **2kHz 时只嗡不转 / 转弯慢**：PWM 频率过高或占空比不足，现固定 1kHz；左右动力不一致靠 900/1000 配平。
