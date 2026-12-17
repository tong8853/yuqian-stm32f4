# 粤嵌 GEC-M4（STM32F407ZET6）嵌入式学习仓库

基于粤嵌 GEC-M4 开发板（STM32F407ZET6，LQFP144，168MHz）的裸机开发工程与学习资料。
开发方式：**STM32F4 标准外设库（SPL）+ Keil µVision（ARMCC V5.06u5）**，非 Makefile / HAL。

## 目录结构

```
粤嵌/
├── CAR_TRACK_PWM_引脚连接.md      # 循迹小车引脚接线说明（自包含，可直接转发）
├── .gitignore
└── STM32F4环境/
    ├── GEC-M4_硬件速查.md          # 板级引脚速查表（按原理图核对）
    ├── GEC-M4开发板引脚映射表.xlsx
    ├── 每日文档/                   # 课件 PDF
    ├── Libraries/                  # 公共外设库（各工程共用）
    │   ├── CORE/                   # CMSIS / 启动文件
    │   ├── FWLIB/                  # STM32F4 标准外设库
    │   ├── HARDWARE/               # 自定义驱动：led/key/beep/motor/motor_pwm/motor_pwm_tim/
    │   │                           #              line_sensor/track/pid/timer_ctrl
    │   └── SYSTEM/                 # delay 等系统级封装
    ├── Projects/                   # 各章节工程（Keil 工程 .uvprojx）
    │   ├── LED_Blink/              # 寄存器/最简点灯
    │   ├── LED_Blink_SPL/          # 标准库点灯
    │   ├── LED_FLOW/               # 流水灯
    │   ├── EXTI_KEY_LED/           # 外部中断按键控制 LED
    │   ├── LED_KEY_BEEP/           # 按键 + 蜂鸣器
    │   ├── CAR_TRACK/              # 循迹小车（基础版）
    │   ├── CAR_TRACK_FAST/         # 循迹小车（提速版）
    │   ├── CAR_TRACK_PID/          # 循迹小车（PID 调速）
    │   └── CAR_TRACK_PWM/          # 循迹小车（TIM3 硬件 PWM，当前主力工程）
    └── STM32F4环境/
        ├── STM32F4_CODE_模板/      # 课程工程模板
        ├── 2.stm32应用/            # 应用场景参考图
        ├── 4.原理图/               # GEC-M4 原理图 PDF、板卡简图
        ├── 1.datasheet/            # 芯片手册（本地保留，未入库）
        └── 3.软件工具/             # Keil MDK5 等安装工具（本地保留，未入库）
```

> 各工程的 `Objects/`、`Listings/`、`DebugConfig/`、`*.uvguix.*`、`build.log`、`backup/`、`*.zip`
> 均为本机编译/临时文件，已在 `.gitignore` 中排除。
> `1.datasheet/`（约 160MB PDF）和 `3.软件工具/`（约 900MB 安装包）体积过大也不入库，仅保留在本地。

## 硬件与环境

| 项 | 说明 |
|---|---|
| 开发板 | 粤嵌 GEC-M4 |
| MCU | STM32F407ZET6，512KB Flash / 192KB SRAM / 64KB CCM |
| 时钟 | HSE 8MHz，PLL 后系统时钟 168MHz |
| 电机驱动 | YL-86 两路（低电平有效），TIM3 CH1~CH4 → PC6/PC7/PC8/PC9 |
| 循迹模块 | 3 路红外对管，PB6 / PE5 / PE6 |
| 下载 | CH340 USB 串口 ISP（COM9），板上无 ST-Link |
| 编译 | Keil µVision5 + ARMCC V5.06u5 |

接线细节见根目录 [`CAR_TRACK_PWM_引脚连接.md`](CAR_TRACK_PWM_引脚连接.md) 与
[`STM32F4环境/GEC-M4_硬件速查.md`](STM32F4环境/GEC-M4_硬件速查.md)。

## 快速开始

1. 安装 Keil MDK5 与 STM32F4 DFP（或使用课程提供的 MDK5）。
2. 用 Keil 打开对应工程，例如 `STM32F4环境/Projects/CAR_TRACK_PWM/CAR_TRACK_PWM.uvprojx`。
3. 编译后通过 FlyMcu / 串口 ISP（CH340，COM9）烧录到开发板。
4. 公共驱动改动位于 `STM32F4环境/Libraries/HARDWARE/`，多个工程共享，改动前注意影响范围。

## Git 约定

- 主分支：`main`
- 仓库只保存源码、工程配置与文档；编译产物和大体积工具资料不入库。
- 远程仓库：GitHub（`tong8853/yuqian-stm32f4`，公开），`origin` 已关联，默认推送 `main`
- 自动快照：本机 Windows 计划任务 `Yuqian_AutoGitPush` 每 10 分钟检查一次工作区，有改动则自动
  `git add -A && git commit && git push`（脚本 `.workbuddy/autopush.sh`，日志 `.git/autopush.log`）。
  该任务重复周期为 3 天，到期自动停止。
