@echo off
setlocal
cd /d "%~dp0\..\.."
echo [STEP62] Analyze UART captures only. Does not modify FPGA RTL / CST / Gowin project.
py tools\evaluation\analyze_captures.py --root "%CD%"
if errorlevel 1 goto :fail
echo [INFO] Open reports\baseline_eval_v1\baseline_summary.md
echo [INFO] Open reports\baseline_eval_v1\REVIEW_FRAMES.html in Chrome/Edge
exit /b 0
:fail
echo [FAIL] Baseline report generation failed
exit /b 1
