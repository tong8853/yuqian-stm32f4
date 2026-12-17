@echo off
rem ============================================================
rem  串口 ISP 烧录: 先 build.bat 生成 out\LED_Blink.hex
rem  烧录前请把 BOOT0 接 3V3、BOOT1 接 GND 并按一下复位
rem ============================================================
setlocal
cd /d "%~dp0"
set HEX=%~1
if "%HEX%"=="" set HEX=out\LED_Blink.hex

set PY=D:\conda\python.exe
if not exist "%PY%" set PY=python

"%PY%" tools\stm32isp.py flash "%HEX%" -p COM9 --wait 20
echo.
echo 烧录完成后: BOOT0 拨回 0, BOOT1 保持 0, 按一下复位即可运行
pause
