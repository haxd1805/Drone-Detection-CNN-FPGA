@echo off
setlocal
cd /d "%~dp0"
py -m pip install -r requirements.txt || exit /b 1
py step60_live_monitor.py --mode replay --replay sample_board --demo-interval 1.5 --scale 4
pause
