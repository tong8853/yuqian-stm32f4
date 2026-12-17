# GEC-M4（STM32F407ZET6）硬件速查表

> **用途**：写代码/查引脚先看这份表，不用每次翻 PDF。
> **规则**：表里没有的，再去 `STM32F4环境/STM32F4环境/4.原理图/GEC-M4原理图.pdf` 里查；
> 查完把结论按同样格式补进本表（写清"来源页 + 核对日期"）。
> **PDF 怎么查**：文字提取看网络标号；引脚连线必须 `--format png` 渲染成图再裁图看（文字顺序不可靠）。

- 资料根目录：`C:/Users/93429/DeskBox/文件格子/Project/粤嵌/STM32F4环境/STM32F4环境/`
- 原理图：`4.原理图/GEC-M4原理图.pdf`（9 页）；板图：`4.原理图/stm32M4开发板简图.jpg`

---

## 1. 板子总览

| 项 | 内容 |
|---|---|
| 板子 | 粤嵌 GEC-M4 |
| MCU | STM32F407ZET6，LQFP144，512KB Flash / 192KB SRAM / 64KB CCM |
| 外部晶振 | HSE 8MHz（PH0=OSC_IN pin23 / PH1=OSC_OUT pin24） |
| 模板默认时钟 | PLL_M=8, N=336, P=2 → **168MHz**（`system_stm32f4xx.c`，`HSE_VALUE=8000000`） |
| 串口 | CH340 USB 转串口，枚举为 **COM9**（插板子 "USB UART" 口） |
| 调试 | 只有 SWD 排针（JTCK/JTMS/…），**板载没有 ST-Link** → 下载走串口 ISP |
| 其它板载 | USB HOST、以太网 RJ45、CAN、RS485、TF 卡、TFTLCD 接口、摄像头接口、MPU6050、DHT11、光敏、红外、4 按键、4 LED、蜂鸣器、ESP8266 接口、SPI Flash、RTC 电池（来源：资料目录/前期勘察，引脚未逐个核对） |

---

## 2. 引脚速查（已对原理图核对）

### 2.1 LED（来源：02-KEY_LED 页 + 01-CPU 页，2026-12-14 核对）

阳极经 330R 接 VDD3V3，阴极接 GPIO → **低电平点亮**

| 板上丝印 | 网络标号 | MCU 引脚 | LQFP144 脚号 | 备注 |
|---|---|---|---|---|
| D1 | LED0 | **PF9** | 21 | 330R 上拉 |
| D2 | LED1 | **PF10** | 22 | 330R 上拉 |
| D3 | LED2 | **PE13** | 66 | 复用 FSMC_D10 |
| D4 | LED3 | **PE14** | 67 | 复用 FSMC_D11 |

### 2.2 按键（来源：02-KEY_LED 页 + 01-CPU 页，2026-12-15 核对）

一端接 GND，一端经 10K 上拉到 VDD3V3（R31~R34），**按下 = 低电平**；软件配**上拉输入**

| 板上按键 | 开关位号 | 原理图网标 | MCU 引脚 | LQFP144 脚号 |
|---|---|---|---|---|
| KEY1 | S1 | KEY0 | **PA0** | 34 |
| KEY2 | S2 | KEY1 | **PE2** | 1 |
| KEY3 | S3 | KEY2 | **PE3** | 2 |
| KEY4 | S4 | KEY3 | **PE4** | 3 |

> 注意：原理图网标是 `KEY0~KEY3`，板上/题目叫 `KEY1~KEY4`，差一位。
> 外部中断：KEY1~4 分别对应 **EXTI0 / EXTI2 / EXTI3 / EXTI4**（GPIOA Pin0、GPIOE Pin2/3/4），上拉空闲高 → **下降沿触发**；4 条线各占一个 IRQ（EXTI0_IRQn、EXTI2_IRQn…），启动文件里有弱定义的同名 Handler。

### 2.3 蜂鸣器（来源：02-KEY_LED 页 + 01-CPU 页，2026-12-15 核对）

| 名称 | 网络标号 | MCU 引脚 | LQFP144 脚号 | 电路 | 电平 |
|---|---|---|---|---|---|
| 蜂鸣器 LS2 | BEEP | **PF8** | 20 | PF8 → R39(1K) → Q1(S8050 NPN) 基极；R40(10K) 基-射下拉；发射极 GND；集电极接 LS2 → VCC5V | **高 = 响，低 = 不响** |

### 2.4 其它已核对到的网络（01-CPU 页）

| 网络标号 | MCU 引脚 | 脚号 | 说明 |
|---|---|---|---|
| GBC_KEY | PF6 | 18 | 游戏手柄按键输入 |
| LIGHT_SENSOR | PF7 | 19 | 光敏 |
| DCMI_D6 / DCMI_D7 | PE5 / PE6 | 4 / 5 | 摄像头数据 |
| FSMC_D4 ~ FSMC_D12 | PE7 ~ PE15 | 58,59,60,63,64,65,66,67,68 | D10=PE13, D11=PE14（即 LED2/LED3） |
| FSMC_NBL0 / NBL1 | PE0 / PE1 | 141 / 142 | |
| BOOT0 | BOOT0 | 138 | 启动选择 |

### 2.5 小车电机驱动 YL-86（Day3，2026-12-16：资料 + 实测）

模块：YL-86 两路电机驱动，6P 黑色排针 `B-1A B-2A GND VCC A-1A A-1B`；4P 绿端子接两个直流电机；VCC→3V3/5V，GND→GND

**输入低电平有效**——某脚接 GND 该方向就转，不接/高电平不动作（实测）：

| 排针 | 接 GND 时动作 | 接开发板 | P8 脚号（网标，= 课件 Camera 编号） |
|---|---|---|---|
| B-1A | 左轮 **后转** | **PB7** | 3 (DCMI_VSYNC) |
| B-2A | 左轮 **前转** | **PD6** | 4 (DCMI_SCL) |
| A-1A | 右轮 **后转** | **PA4** | 5 (DCMI_HREF) |
| A-1B | 右轮 **前转** | **PD7** | 6 (DCMI_SDA) |

- 同一轮两脚都输出高 = 停；两脚都拉低别用（同时导通）
- 课件《Day3》文字把 B-1A 写成"左轮正转"是错的，以实测为准（B-1A=左后退）
- 软件占空比调速：周期 ≤20ms，占空比建议 >70%；例：前进脚低 8ms + 脚高 2ms = 80% → 等效 80% 电压
- **上电误转（2026-12-16）**：STM32 复位后 GPIO 是浮空输入、ODR=0，YL-86 低有效会把浮空当"低"→右轮前转脚 A-1B(PD7) 一上电就触发。代码解决：`Motor_Init()` 里**先 `GPIO_SetBits` 把 4 脚 ODR 预置 1，再 `GPIO_Init` 成推挽输出**（先置高再切输出，避免切输出瞬间的低电平毛刺）；若复位瞬间也要求绝对不动，硬件在 4 根控制线上各加 10K 上拉到 3V3（模块 VCC 用 3V3 时高电平更稳）

### 2.6 红外循迹模块（Day3，3 路红外对管，来源：Day3 课件 + 01-CPU 页）

模块 5P 排针（丝印）`VCC L C R GND`；VCC→3V3/5V，GND→GND，L/C/R 接开发板 GPIO 输入（浮空）

- 电平：**对着黑线**→无反射→**OUT 高 1**（模块 LED 灭）；**对着白底**→有反射→**OUT 低 0**（LED 亮）
- 校准：模块压黑线上拧电位器，让对应 LED 熄灭；离开黑线 LED 亮
- 本次选线（P8 的 13/14/15 脚，纯 DCMI 数据脚）：

| 探头 | 引脚 | 网标 | P8 脚号（= 课件 Camera 编号） |
|---|---|---|---|
| L | **PB6** | DCMI_D5 | 13 |
| C | **PE5** | DCMI_D6 | 14 |
| R | **PE6** | DCMI_D7 | 15 |

- 判线表（l/c/r：1=该探头正对黑线）：`010` 直行、`100`/`110` 左转、`001`/`011` 右转、`111` 全黑(横线/出界) 停、其余（全白丢线、`101`）停

### 2.7 P8 Camera 排针引脚表（01-CPU 页，2026-12-16 按截图修正）

> **1、2 脚是电源**：1=VDD3V3、2=GND（C61 100nF 去耦电容跨接两者）；**信号从 3 脚起**。
> 课件里的 "Camera n" 就是 P8 的第 n 脚（不再有偏移）。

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

- 修正记录：2026-12-16 早先版本误把 1/2 脚当成 VSYNC/SCL（整体错一行），已按用户截图改正
- 仍未核对 GPIO 的：7 RESET、12 D4、16 PCLK、18 PWDN

---

## 3. 启动模式 / 下载（来源：`3.软件工具/串口下载/STM32F4串口下载教程.docx` + 实测）

| BOOT1 | BOOT0 | 启动区 | 用途 |
|---|---|---|---|
| x | 0 | 主 Flash | 正常运行用户程序 |
| 0 | 1 | 系统存储器（内置 Bootloader） | **串口 ISP 下载** |
| 1 | 1 | SRAM | 调试用 |

- 跳线位置：板子下方「启动选择端口」，旁边是「复位按键」和「4 个 LED」
- 下载步骤：BOOT0→3V3、BOOT1→GND，按 RESET（或重新上电）→ 烧录 → 改回 BOOT0=0、BOOT1=0，再按 RESET
- 关键点：**CH340 的 DTR#/RTS# 悬空** → FlyMcu 要勾"不使用 RTS 和 DTR"；也没法软件自动复位/自动进 ISP，只能手动拨跳线 + 按 RESET
- 串口参数：**115200 8E1**（Bootloader 固定偶校验）
- 串口协议要点（自己写工具时）：
  - 同步 `0x7F` → ACK `0x79` / NACK `0x1F`；已在 Bootloader 里再发 `0x7F` 会回 NACK，可直接发后续命令
  - 芯片 PID = `0x0413`（STM32F40x）
  - **别去解析 GET(0x00) 的返回帧**：这颗 3.x Bootloader 回的列表长度跟手册对不上，读短了会让后面所有命令错位（症状：莫名收到 0x00/0x01）
  - 命令字节之间留 ~10ms；用到的命令：`0x44` 全片擦除（0xFFFF）、`0x31` 写 Flash（≤256B/包，4 字节对齐）、`0x11` 读、`0x21` GO

---

## 4. 工程 / 构建 / 烧录速查

- 目录约定（2026-12-15 重构）：
  - `STM32F4环境/Libraries/CORE`、`Libraries/FWLIB`：ST 的库（从厂家模板拷出）
  - `STM32F4环境/Libraries/SYSTEM/`：系统级公用代码 `delay.c/.h`（`Mdelay_Lib(ms)` / `Udelay_Lib(us)`，SysTick 1ms 中断）
  - `STM32F4环境/Libraries/HARDWARE/`：板级驱动模块（所有工程共用一份）
    - `led.c/.h`：`LED_Init / LED_On / LED_Off / LED_Toggle / LED_AllOn / LED_AllOff`，编号 `LED_D1~LED_D4`
    - `key.c/.h`：`KEY_Init`（上拉输入）/ `KEY_IsPressed(key)` / `KEY_Scan()` 返回 bitmask（bit0~3 = KEY1~4）
    - `beep.c/.h`：`BEEP_Init / BEEP_On / BEEP_Off`
  - `STM32F4环境/Projects/<工程名>/`：自己的工程，`src/` 只放 `main.c` + 芯片配置（`stm32f4xx_conf.h`、`stm32f4xx_it.c/.h`、`system_stm32f4xx.c/.h`、`stm32f4xx.h`、`main.h`）
  - `STM32F4环境/STM32F4环境/STM32F4_CODE_模板/`：厂家参考模板，保持原样
- 标准库工程统一 include 路径（五个，顺序固定）：
  `..\..\Libraries\CORE;..\..\Libraries\FWLIB\inc;..\..\Libraries\SYSTEM;..\..\Libraries\HARDWARE;.\src`
  用到的模块文件在 uvprojx 里按组挂：`SYSTEM` 组挂 `..\..\Libraries\SYSTEM\delay.c/.h`，`HARDWARE` 组挂 `..\..\Libraries\HARDWARE\*.c/.h`
- 标准库工程宏：`STM32F40_41xxx, USE_STDPERIPH_DRIVER`；芯片 `STM32F407ZETx`；编译器 ARMCC V5.06 u5（AC5）
- 模板里可用的延时：`delay.c/.h` 的 `Mdelay_Lib(ms)` / `Udelay_Lib(us)`（SysTick 中断，`SysTick_Handler` 在 delay.c）
- 编译（命令行，不打开 Keil）：
  `D:/Keil_v5/UV4/UV4.exe -b <abs>/<工程名>.uvprojx -j0 -o <abs>/build.log`
  （退出码 0=OK 1=有警告 2=有错误；日志是 GBK，用 `iconv -f GBK -t UTF-8` 看）
- 烧录：`D:\conda\python.exe Projects/LED_Blink/tools/stm32isp.py flash <hex> -p COM9 --wait 15`
- CAR_TRACK 三份 hex（`main.c` 的 `#define CAR_MODE` 切换，改完 UV4 重新编）：
  - `Objects/CAR_TRACK.hex`：MODE 0 正式循迹
  - `Objects/CAR_TRACK_MODE1_MotorTest.hex`：电机自检（前进→停→后退→停→左转→停→右转→停，各 2s/1s 循环；车架空看方向）
  - `Objects/CAR_TRACK_MODE2_TrackTest.hex`：探头自检（板载 D1/D2/D3 = L/C/R，亮=白底有反射，灭=黑线/无反射）
  - 注意：COM9 被 FlyMcu/串口助手占用时脚本会报 PermissionError，先关掉对应串口
- 高效循迹工程 `Projects/CAR_TRACK_FAST`（3 路红外不变，只升级控制；`Objects/CAR_TRACK_FAST.hex`）
  - `Libraries/HARDWARE/motor_pwm.c/.h`：软件 PWM，`MotorPwm_Init / MotorPwm_SetDuty(左,右) 0~10 档 / MotorPwm_Step(phase)`；周期 10ms = 10 个 1ms 节拍，前 duty 拍驱动、其余两脚高滑行
  - `motor.c/.h` 新增 `Motor_LeftWheel(dir) / Motor_RightWheel(dir)`（+1 前 / -1 后 / 0 停）
  - main.c：每 10ms 一帧：读 L/C/R → 误差 e2（010=0，011=+1，001=+2，110=-1，100=-2）→ left=BASE+KP*e2、right=BASE-KP*e2（限幅 0~10）→ 10 拍 PWM
  - 可调：`BASE_DUTY`=8（直行 80%）、`KP_DUTY`=3、`LOST_HOLD_FRAMES`=20（全白丢线沿用上次修正 200ms；0=即停）；111/101/丢线超时 → 两轮 0 档
  - 内侧轮只减速不反转（vs CAR_TRACK 的原地转），10ms 控制帧 = 100Hz
- 定时器 PWM 循迹工程 `Projects/CAR_TRACK_PWM`（`Objects/CAR_TRACK_PWM.hex`，算法同 CAR_TRACK_FAST，执行换硬件 PWM）
  - `Libraries/HARDWARE/motor_pwm_tim.c/.h`：**TIM3 四通道**（`GPIO_AF_TIM3`，APB1 定时器时钟 84MHz，PSC=84-1 → 1MHz，ARR=1000-1 → **1kHz**（周期 1ms；2026-12-16 经 2kHz→250Hz→1kHz），占空比分辨率 0.1%，0~1000 千分比）
  - 输出极性 **OCPolarity_Low**：CCR = 该方向脚“拉低”比例（0=恒高/不动作，1000=恒低/全速）；CCR 预装载防毛刺；PC6~PC9 先上拉+SetBits 防上电误转
  - API：`MotorTimPwm_Init / MotorTimPwm_SetLeft(int16_t -1000~+1000) / SetRight / Stop`
  - ★ 接线改 4 根：P8-8 PC6(CH1)=B-2A 左前进、P8-9 PC7(CH2)=B-1A 左后退、P8-10 PC8(CH3)=A-1B 右前进、P8-11 PC9(CH4)=A-1A 右后退（原 P8-3/4/5/6 拔掉）；循迹仍 P8-13/14/15（PB6/PE5/PE6）；PC6~PC9 原为 SDIO/DCMI（不插卡无冲突）
  - **★ 2026-12-17 17:35 main.c 已整体重构**（旧版源码 `backup/main_legacy_20261217.c`、旧 hex `Objects/legacy/`）。新架构：**传感器查表解码 `SENSE_TAB[Track_Read()]` → 6 状态显式状态机 → 执行器**，决策层与执行层解耦
    - 记忆变量由旧版 4 套（`last_side`/`last_sensor`/`trend`/`trend_age`）合并为 `last_e`（最后有效偏差 -2..+2，5 档刻度等价半格位置）+ `last_dir`（最近非零方向）
    - 基础：`BASE_LEFT 900 / BASE_RIGHT 1000 / KP_TURN 400 / FRAME_MS 10`；传感器每周期 `SENSOR_VOTES 3` 次多数表决；所有时间参数经 `MS2CYC()` 换算，脉冲模式自动适配
    - `ST_TRACK` 比例差速；**`|e|=2` 持续 `SHARP_HOLD_MS 80` → 两轮反向原地转**（`SPIN_SPEED 750`，双轮前驱转弯半径≈0）
    - `ST_GAP` 短时 000（缝隙盲区，`GAP_HOLD_MS 400`）：`last_e` 外推 + 朝 `last_dir` 定向扫描（`GAP_WIGGLE_AMP 320` / `GAP_WIGGLE_MS 50` / `GAP_BIAS 200`）
    - `ST_SEARCH` 长时 000：前进摆头 `SEARCH_FWD_MS 2000` → 原地转摆头（`SEARCH_SPIN_MS 600` 换向）→ 单轮 `SEARCH_MAX_MS 6000` 后短停 300ms 反向重启，不永久死停
    - `ST_CROSS` 111（三路全黑）**不再直接停车**：慢速 `380/420` + 微摆头 `CROSS_WIGGLE_AMP 150`。判终点两条：① 111 持续 `CROSS_STOP_MS 500` 仍全黑 → 停；② 穿过横线后摆头搜索 `CROSS_PROBE_MS 2500` 仍无线 → 停（直角弯前横线后面有线，一定能搜到）；`probe_cnt` 在找回线时清零
    - `ST_EDGE` 101 两侧压线按 `last_dir` 温和靠线；`ST_STOP` 终点停机（`STOP_RECOVER 1` 调试可恢复）
    - 从 000/111/101 找回线时 `SOFT_HOLD_MS 150` 软着陆（KP 减半 + 限速 800）
    - **★ 2026-12-17 17:55 曲率自适应降速 `CURVE_ADAPT_ENABLE 1`**（纯软件补偿，关掉=改动前行为）。实测**线宽 1cm / 探头间距 1.75cm**：探头排与黑线夹角 θ 时相邻探头投影间距 = `1.75·cosθ`，θ<15° 时仍 > 线宽 → `110`/`011` 不出现，偏差只有 0/±2 三档；θ≳30° 才会出现 `e=±1`
      - `adapt_update()`：偏差活动度漏积分器 `score = score - (score>>5) + 16·|e|`（回正后约 270ms 才回升）+ 左右翻转分 `flip_score`（每次翻转 +40、每周期 −1，≥80 判蛇形）
      - 三档基准：活动度 <30 → 满速 900/1000；≥30 → 中速 `ADAPT_MID 700/780`；≥110 或翻转分≥80 → 慢速 `SLOW 450/500`。**降速立即生效、回升走斜坡** `ADAPT_ACCEL_STEP 6`/周期（450→900 约 750ms）
      - 离开 `ST_TRACK`（盲区/搜索/横线）期间强制慢速档 + 活动度下限 110，回来后从慢速斜坡回升
      - `e=±1` 只在车身歪 ≈30° 以上才出现 → 自适应档下按急弯处理（不再只认 |e|=2）；`SHARP_HOLD_MS_EFF` 80→**50** 更早进原地转
      - hex：`CAR_TRACK_PWM.hex`（自适应开，Code=3996）、`CAR_TRACK_PWM_NO_ADAPT.hex`（自适应关，Code=3776，A/B 对照）、`CAR_TRACK_PWM_PULSE.hex`（自适应+脉冲，Code=3988），均 0E0W
    - **★ 2026-12-17 18:10 实测反馈「蛇形弯还是冲出去 / 锐角急弯转不过去 / 断头后找线」→ 三处改动**
      - **线尾检测 `LINE_END_ENABLE 1`**：连续 010 达 `LINE_END_STABLE_MS 300` 后突现 000 且持续 `LINE_END_MS 120` → 判线尾/折返角 → `move_gap()` **立刻停车**（不再蛇行前冲，冲过顶点就没有回头路），`LINE_END_MS` 后升级搜索。缝隙盲区仅 2.5mm 宽、横向漂过通常 <50ms，120ms 门限可过滤
      - **搜索顺序反转**（`search_phase`）：先**原地转扫一整圈** `SEARCH_SPIN_MS 1500`（不位移、覆盖 360°，折返/直角弯的线在车后方只有原地转扫得到），转满换向再进**前进摆头** `SEARCH_FWD_MS 2000`；`ST_CROSS→ST_SEARCH` 与超时重启都不再靠 `cnt = FWD+1` 跳阶段，统一重置 `search_phase/phase_cnt`。★ `1500ms` 是按「轮距 15cm、两轮 ±700」估的 ≈一圈，**需按实测标定**
      - **蛇形档**：`flip_score ≥ ADAPT_FLIP_THR` → 基准降到 `SERP_LEFT 380 / SERP_RIGHT 420`（比 SLOW 更慢），且急弯判定延到 `SERP_SHARP_MS 150`（蛇形里原地转太猛会把车甩出去）；翻转记忆 `ADAPT_FLIP_STEP 40→60`（600ms）、阈值 `80→120`
      - **折返顶点宽限**：`ST_EDGE`(101) 前 `EDGE_GRACE_MS 200` 只慢速直行不靠线（顶点处两段线靠得近会短暂读到 101）
      - **`SPEED_PROFILE` 开关**：0 = `BASE 900/1000`（默认）/ 1 = `750/830`（保守，蛇形还冲就烧这个）
      - hex 0E0W：`CAR_TRACK_PWM.hex` 4196（默认）/ `CAR_TRACK_PWM_SLOWBASE.hex` 4196（保守档）/ `CAR_TRACK_PWM_NO_LINEEND.hex` 4164（线尾检测关）/ `CAR_TRACK_PWM_PULSE.hex` 4192
    - hex（改动前）：`CAR_TRACK_PWM.hex`（连续 PWM，Code=3716）、`CAR_TRACK_PWM_PULSE.hex`（`CTRL_MODE 1`，Code=3704）
  - 旧版（12-16 ~ 12-17 09:50）的 `gap_walk`/`fwd_scan`/`lost_spin`/`CALC_GAP_DIR`/`GAP_TUNE_LEVEL`/`STATE_PREDICT_ENABLE`/`LOST_RESTART_ENABLE` 已在重构中废弃，细节见 `backup/main_legacy_20261217.c`
  - 不能直接用旧脚做硬件 PWM 的原因：PA4/PD6/PD7 在 F407 无定时器复用（仅 PB7=TIM4_CH2）
  - 自检开关 `CAR_TEST_MODE`（`main.c`）：0=循迹；1=电机方向自检：前进 2s → 停 1s → 后退 2s → 停 1s 循环（前进查 CH1/CH3，后退查 CH2/CH4，车要架空）。对应 hex：`Objects/CAR_TRACK_PWM_MOTOR_TEST.hex`；正式：`Objects/CAR_TRACK_PWM.hex`
  （脚本在 `Projects/LED_Blink/tools/`，基于 pyserial 3.5；`probe` 模式只握手）
- **PID 循迹工程 `Projects/CAR_TRACK_PID`（2026-12-16 新建，借鉴"虚拟传感器/状态机预测/增量式PID"，`Objects/CAR_TRACK_PID.hex`）**
  - 接线与 CAR_TRACK_PWM 完全相同（电机 P8-8~11 = PC6~PC9，循迹 P8-13/14/15）
  - 新增三个 HARDWARE 模块：
    - `line_sensor.c/.h` 虚拟传感器：3 帧多数表决 + 加权平均虚拟中心偏差 `e = Σ(w_i·b_i)/Σb_i`（w=-1000/0/+1000）+ 状态机历史预测（000 时按 `last_side`/`trend` 外推虚拟偏差）+ 偏差一阶低通
    - `pid.c/.h` 增量式 PID（`Δu = Kp(e-e1)+Ki·e+Kd(e-2e1+e2)`），带**积分分离**（|e|>200 不积分）与输出限幅
    - `timer_ctrl.c/.h` **TIM7 基本定时器**做控制帧节拍（84MHz/84=1MHz，ARR=5ms），`TIM7_IRQHandler` 在本模块里；优先级 1（低于 SysTick）
  - main.c 状态机：`ST_TRACK`（含 000 盲区预测期）/ `ST_CROSS`（111 直行冲横线，超 2s 判终点停）/ `ST_SEARCH`（持续 000 > 300ms 原地旋转找线，600ms 反向，6s 停）/ `ST_STOP`
  - 控制全在 TIM7 中断里按 5ms 帧跑（不再用 `Mdelay_Lib` 轮询）；弯道按 |e| 降速（`SLOW_AMOUNT 300`）+ 轮速斜坡 `RAMP_STEP 60`/帧
  - 默认参数：`FRAME_MS 5`、`BASE_LEFT 900 / BASE_RIGHT 1000`、`KP 0.60 / KI 0.0005 / KD 0.30 / OUT_MAX 900 / I_SEP 200`、`GAP_MAX_FRAMES 60`、`CAPTURE_HOLD_FRAMES 30`（Kp 减半 + 限速 800）
  - `CAR_TEST_MODE`：0=循迹；1=电机自检（架空）；2=探头自检（D1/D2/D3=L/C/R）
  - 编译：`D:/Keil_v5/UV4/UV4.exe -b <abs>/CAR_TRACK_PID.uvprojx -j0 -o <abs>/build.log` → **0 Error 0 Warning，Code=5224**
  - 局限：3 路数字量下加权平均仍只有 5 档（-1000/-500/0/+500/+1000），连续性靠低通 + D 项；MPU6050 角速度内环**未接入**（板载 I2C 脚位未核对）
  - **18:59 修复**：正压中线 `010` 时 trend/last_side 都为 0，线滑进 C-L / C-R 缝里变 `000` 后虚拟偏差为 0 → 车沿缝直走直到升级搜索并停机。ST_TRACK 的 GAP 分支改为：有方向信息时加定向偏置 `GAP_BIAS 200`；无方向信息时**左右微摆** `GAP_DITHER_AMP 250` / 每 `GAP_DITHER_FRAMES 12` 帧(60ms) 换向。重编 0E0W，Code=5348

---

## 5. 原理图页码索引（GEC-M4原理图.pdf）

| 页 | 文件名 | 内容 |
|---|---|---|
| 1 | 01-CPU | MCU 引脚、SRAM/NAND、BOOT、复位、晶振 |
| 2 | 02-KEY_LED | 4 颗 LED、4 个按键、蜂鸣器 |
| 3 | 03-UART_USB | 串口/USB |
| 4 | 04-SD_LCD_CAMERA_WIRELESS | SD/TF、LCD、摄像头、无线 |
| 5 | （文字提取没拿到文件名，待查） | — |
| 6 | 06-AUDIO | 音频 |
| 7 | 07-EARTHNET | 以太网 |
| 8 | 08-POWER | 电源 |
| 9 | 09-CAN-RS485 | CAN / RS485 |

---

## 6. 待查 / 未核对

- 第 5 页标题；各外设（LCD、SD、以太网、CAN、RS485、MPU6050、DHT11、ESP8266、SPI Flash 等）的具体引脚
- 按键/LED 在板子上的物理排列顺序（简图分辨率太低看不清丝印）
- 蜂鸣器是有源还是无源（原理图符号是 LS2 扬声器 + S8050 开关驱动，代码按"高电平直通"处理）

---

## 7. 变更记录

| 日期 | 变更 |
|---|---|
| 2026-12-14 | 建表：LED0~3 = PF9/PF10/PE13/PE14（低电平点亮）；CH340=COM9；BOOT 表 |
| 2026-12-16 | 补 Day3 小车：YL-86 驱动（低电平有效：B-1A=PB7 左后退、B-2A=PD6 左前进、A-1A=PA4 右后退、A-1B=PD7 右前进）；红外循迹 L/C/R = PB6/PE5/PE6；P8 Camera 排针引脚表；模块 `Libraries/HARDWARE/motor.c/.h`、`track.c/.h`、工程 `Projects/CAR_TRACK` |
| 2026-12-16 修正 | **P8 脚号错一行已改正**：1=VDD3V3、2=GND（去耦 C61），信号从 3 脚起；电机接 P8-3/4/5/6，循迹接 P8-13/14/15；课件 Camera 编号=P8 脚号 |
| 2026-12-16 | `Motor_Init()` 改为先预置 ODR=1 再切推挽输出，解决上电/复位瞬间 YL-86 低有效误触发（右轮默认前转） |
| 2026-12-16 | CAR_TRACK `main.c` 增加 `CAR_MODE` 0/1/2 测试开关，产出 MODE1 电机自检、MODE2 探头自检、MODE0 正式三份 hex |
| 2026-12-16 | 新增 `Libraries/HARDWARE/motor_pwm.c/.h`（软件 PWM 0~10 档）与 `motor.c` 的 `Motor_LeftWheel/RightWheel`；新建高效循迹工程 `Projects/CAR_TRACK_FAST`（10ms 控制帧 + 比例差速 + 丢线保持），Code=1728 |
| 2026-12-16 | 新增 `Libraries/HARDWARE/motor_pwm_tim.c/.h`（TIM3 CH1~4@PC6~PC9 硬件 PWM（先 2kHz 后改 250Hz）0.1%）；新建 `Projects/CAR_TRACK_PWM`（换 4 根线到 P8-8~11），Code=2704 |
| 2026-12-16 | CAR_TRACK_PWM 调参：PWM 频率 2kHz→**250Hz**（PSC=336-1）；直行基准改左右分开 `BASE_LEFT_SPEED=900 / BASE_RIGHT_SPEED=1000`（左轮 90%、右轮 100% 才跑直）；三份 hex 重编 |
| 2026-12-16 | CAR_TRACK_PWM 转弯偏慢：PWM 频率 250Hz→**1kHz**（PSC=84-1）；注：转弯力度主要靠 `KP_SPEED`（当前 300），提频帮助有限 |
| 2026-12-16 | CAR_TRACK_PWM：`KP_SPEED` 300→**400**；新增 `CTRL_MODE`（0 比例连续 / 1 **脉冲步进“一突一突”**：直行 120ms 脉冲、修正 |e2|=1 60ms / 2 110ms，内外轮 1000/0，脉冲后停 30ms；丢线盲走 4 步）；`Objects/CAR_TRACK_PWM_PULSE.hex` |
| 2026-12-16 | CAR_TRACK_PWM **丢线按侧搜索**：实时记 `last_side`（黑线最后在车左/中/右：-1/0/+1）；全白 000 时：中→直行找 `LOST_CENTER_FRAMES`=8 帧(80ms)、左/右→朝该侧强修正 `LOST_SIDE_FRAMES`=30 帧(300ms)（脉冲模式 2/5 步）；111/101 仍停。Code 比例=2780 / 脉冲=2812；4 份 hex 重编 |
| 2026-12-16 17:19 修正 | 用户反馈「三灯全亮不知道回正」：旧版超时即永久停车、修正力度不足、010 抹掉方向记忆、111/101 污染计数。改为**丢线摆头找线状态机**：原地旋转 + 每帧采线 + 找到即退 + 600ms 自动反向摆头 + 6s 才停机；方向记忆改衰减式；111/101 不破坏搜索状态。比例 Code=2856、脉冲 Code=2912，`CAR_TRACK_PWM.hex` / `CAR_TRACK_PWM_PULSE.hex` 重编 0E0W |
| 2026-12-16 17:32 | 用户反馈「黑线刚好在 L-C / C-R 之间导致三灯全亮」= 三路数字探头的**缝隙盲区**（黑线窄于探头间距），不是丢线。000 改分级：前 12 帧 `gap_walk()` 降速蛇行 + 追趋势（trend=进 000 前 e2 变化方向），超过才摆头搜索；脉冲模式 `pulse_gap_step()` 4 步蛇行脉冲。硬件根治办法记入 4 节。比例 Code=3004、脉冲 Code=3072，两份 hex 重编 0E0W |
| 2026-12-16 18:08 | 用户反馈「还是这个问题，调整参数试试」→ 17:32 那组太保守（120ms 窗口、摆幅 180、无方向偏好）。改**定向蛇行**：`gap_dir = trend` 优先、trend=0 退用 `last_side`，先朝该侧摆一个半周期再反向 + 整体偏置；新增 `GAP_TUNE_LEVEL` 1 标准 / 2 强两档。产出三份 hex：`CAR_TRACK_PWM.hex`(1档 Ctrl0, Code=3040)、`CAR_TRACK_PWM_GAP_STRONG.hex`(2档 Ctrl0, 3048)、`CAR_TRACK_PWM_PULSE.hex`(1档 Ctrl1, 3112)，均 0E0W；source 恢复 GAP_TUNE_LEVEL 1 / CTRL_MODE 0 |
| 2026-12-16 19:33 | 采纳另一个 AI 截图 ②「状态机与历史记忆预测」：新增 `STATE_PREDICT_ENABLE` 开关、`last_sensor` 半格刻度(0~4)、`TrackState_t` 显式状态、`predict_state()` / `predict_gap_dir()` / `sensor_center()`、`trend` 时效 `TREND_VALID_FRAMES 30`，`CALC_GAP_DIR()` 宏统一 4 处判向；关闭时回退旧 trend 判向。四份 hex 0E0W：3624（默认）/ 3640（强档）/ 3652（脉冲）/ 3360（NO_PREDICT 对照）；source 默认 STATE_PREDICT 1 / TUNE 1 / CTRL 0 |
| 2026-12-16 18:29 | 用户提议「三灯全亮时向前方摆头去回归有一个灯黑」。结论：该捕获判断 `l\|c\|r` 本就等于主循环 `else` 分支，**单加判断无效**；真正缺的是前进摆头动作与捕获后软着陆。新增 ② `fwd_scan()` 之字形前进摆头（2s）、③ `CAPTURE_HOLD_FRAMES` 内 KP 减半+限速、`101` 改温和靠线；原地旋转降为第 ④ 层。三份 hex 重编 0E0W：3324 / 3340 / 3352 |
| 2026-12-16 18:50 | **新建 `Projects/CAR_TRACK_PID`**（用户要求「借鉴虚拟传感器/状态机预测/增量式PID，用定时器重做」）：新增 `line_sensor` / `pid` / `timer_ctrl` 三个模块，控制帧改 TIM7 定时器中断 5ms，电机仍 TIM3 硬件 PWM；编译 0E0W，Code=5224，hex=`Objects/CAR_TRACK_PID.hex`。MPU6050 角速度内环暂未接入 |
| 2026-12-17 09:50 | 用户问「有没有解决全 0 的状态（三路都没检测到黑线）」→ 复核 `000` 分支，确认四层分级处理已存在（缝隙盲区定向蛇行 400ms → 前进摆头 2s → 捕获软着陆 → 原地旋转摆头），但发现两个残留漏洞并修复：① 6s 超时只 `Stop()`，车静止则探头永远 000 = **永久死停** → 新增 `LOST_RESTART_ENABLE 1`，短停 300ms 后 `lost_cnt` 拉回第 ④ 层起点并反向重启搜索（脉冲模式 3 步）；② 状态机预测只用在 ①② 层，第 ④ 层初始方向仍用旧 `last_side` → 统一改 `CALC_GAP_DIR()`。另加计数饱和防回绕、捕获时清 `rest_cnt`。四份 hex 全部重编 0E0W：3716（默认）/ 3728（强档）/ 3728（脉冲）/ 3436（NO_PREDICT）；source 恢复 STATE_PREDICT 1 / TUNE 1 / CTRL 0 |
| 2026-12-17 17:35 | **CAR_TRACK_PWM main.c 整体重构**（用户：「黑线宽度小于两路间距、三路红外、双轮前驱、急弯要两轮一起转、111 可能是直角弯前横线不是终点、终点是厚黑带」）：新架构 = `SENSE_TAB[Track_Read()]` 查表解码（8 种组合全覆盖）+ 6 状态显式状态机 + 执行层（连续 PWM / 脉冲步进共用决策层）。记忆变量 4 套合并为 `last_e`+`last_dir`；急弯 `|e|=2` 持续 80ms → **两轮反向原地转**（半径≈0）；111 改为慢速+微摆头探测，判终点两条（111 持续 500ms 全黑 / 穿过横线后摆头搜索 2.5s 仍无线）；传感器 3 次多数表决；`MS2CYC()` 统一两种模式的时间参数。旧版备份 `backup/main_legacy_20261217.c` + `Objects/legacy/`。hex 0E0W：3716（默认）/ 3704（PULSE） |
| 2026-12-17 17:56 | 用户指出「110/011 永远不会出现」讲绝对了（探头排不垂直于黑线时会出现）→ **修正认知**：探头排与黑线夹角 θ 时相邻探头投影间距 = `1.75·cosθ`，θ<15° 仍 > 线宽 1cm（不出现），θ≳30° 才出现 `e=±1`，θ=90° 三路同时压线=111。结论从「永远不出现」改为「正常循迹不出现，e=±1 = 车身已歪 ≈30° 以上的严重偏航信号」，并据此在自适应档把 `e=±1` 也按急弯处理。同时落地**曲率自适应降速** `CURVE_ADAPT_ENABLE`（活动度漏积分器 + 翻转分，三档基准，降速立即/回升斜坡，`SHARP_HOLD_MS` 80→50）。hex 0E0W：3996（自适应）/ 3776（NO_ADAPT 对照）/ 3988（自适应+脉冲） |
| 2026-12-17 18:10 | 用户实测反馈「蛇形弯还是容易冲出去；锐角急弯还是不好转过去；折返后断头→找线」→ 落地 ① **线尾检测** `LINE_END_ENABLE`（稳定循迹 300ms 后 000 持续 120ms → 立刻停车，不冲过顶点）② **搜索顺序反转**（先原地转扫一整圈 1500ms 再前进摆头；`search_phase` 取代 `cnt=FWD+1` 跳阶段）③ **蛇形档** `SERP 380/420` + 急弯延到 150ms + 翻转记忆 600ms ④ 折返顶点 `EDGE_GRACE_MS 200` 宽限 ⑤ 新增 `SPEED_PROFILE`（0=900/1000，1=750/830 保守档）。hex 0E0W：4196 / 4196(SLOWBASE) / 4164(NO_LINEEND) / 4192(PULSE)。★ `SEARCH_SPIN_MS 1500` 待按实测标定 |
| 2026-12-17 18:18 | 用户「转弯时两个轮子一起转减小转弯半径」→ **内轮反转差速** `REVERSE_TURN_ENABLE 1`。旧版比例差速把内轮硬钳到 0（只减速不反转），只能等 `sharp_cnt` 攒够 50~150ms 才原地转，白白错过时机。现内轮允许反转：`INNER_REVERSE_GAIN 250`/档、`INNER_REVERSE_MAX 500`；e=±2 普通弯由「外 1000 / 内 200」变「外 1000 / 内 −300」，**半径约减半**；蛇形档单独给 `SERP_REVERSE_GAIN 100` + `SERP_INNER_REV_MAX 250` 防甩尾；软着陆期反转量减半。关掉开关即旧行为。hex 0E0W：4328（默认）/ 4196（NO_REVERSE 对照）/ 4324（PULSE） |
| 2026-12-17 18:30 | **原地转实测标定**：用 `CAR_TEST_MODE 3` 标定程序（±700 两轮反向转 10s），用户实测 **正好 3 圈 → 一圈 3333ms，角速度 ≈108°/s**（折算 90°≈833ms、134° 折返≈1240ms、180°≈1670ms）。旧 `SEARCH_SPIN_MS 1500` 只能转 **162°**，扫不到车后方 = 折返角找不回线的原因之一。改为 `SEARCH_SPIN_MS 3400`（转满一圈）；`SEARCH_MAX_MS` 6000→10000（容纳一整圈+前进摆头）；`CROSS_PROBE_MS` 2500→3600（≥一整圈，终点判据才能覆盖 360°）。hex 0E0W：4332（默认）/ 4324（PULSE）。★ 脉冲模式（CTRL_MODE 1）每周期驱动 80ms+停 30ms，圈速与连续模式不同，需单独标定 |
