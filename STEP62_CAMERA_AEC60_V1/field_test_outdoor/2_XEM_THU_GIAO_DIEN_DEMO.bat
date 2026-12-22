@echo off
title DEMO XEM THU GIAO DIEN FIELD TEST (KHONG CAN CAM MACH)
cd /d "%~dp0"
py field_test_live_monitor.py --mode replay --demo-interval 0.4 --scale 4
pause
