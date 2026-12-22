@echo off
title UAV FPGA - FAST Demo Board UART Telemetry Log (115200 baud)
cd /d "%~dp0"
echo ========================================================================
echo   THU LOG UART TU BAN FAST DEMO HOI DONG (115200 baud - TELEMETRY F=/Q=)
echo ========================================================================
py field_test_live_monitor.py --mode serial --port AUTO --baud 115200 --scale 4
pause
