@echo off
setlocal
cd /d "%~dp0"
py -m pip install -r requirements.txt || exit /b 1
py step60_live_monitor.py --mode serial --port COM6 --baud 115200 --scale 4 --save-dir captures
pause
