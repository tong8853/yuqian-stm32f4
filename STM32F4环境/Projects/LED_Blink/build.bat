@echo off
rem ============================================================
rem  LED_Blink 命令行编译脚本 (Keil MDK5 armcc, 无需打开 Keil)
rem  产物: out\LED_Blink.hex
rem ============================================================
setlocal
set PATH=D:\Keil_v5\ARM\ARMCC\bin;D:\Keil_v5\ARM\ARMCC\bin64;%PATH%
cd /d "%~dp0"
if not exist out mkdir out

echo [1/4] armcc   main.c
armcc --cpu Cortex-M4 -c -O2 main.c -o out\main.o
if errorlevel 1 goto :err

echo [2/4] armasm  startup_stm32f40xx.s
armasm --cpu Cortex-M4 startup_stm32f40xx.s -o out\startup.o
if errorlevel 1 goto :err

echo [3/4] armlink -> out\LED_Blink.axf
armlink --cpu Cortex-M4 --scatter stm32f407.sct out\startup.o out\main.o -o out\LED_Blink.axf
if errorlevel 1 goto :err

echo [4/4] fromelf -> out\LED_Blink.hex
fromelf --i32combined -o out\LED_Blink.hex out\LED_Blink.axf
if errorlevel 1 goto :err

echo.
echo [OK] out\LED_Blink.hex
exit /b 0

:err
echo.
echo [FAIL] 编译/链接失败, 看上面报错
exit /b 1
