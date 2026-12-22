@echo off
setlocal
cd /d "%~dp0"
py -m unittest discover -s tests -v
pause
