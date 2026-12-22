@echo off
setlocal
cd /d "%~dp0"
py tools\step62_selftest.py
if errorlevel 1 (echo [STOP] Static check FAILED. Do not synthesize.& exit /b 1)
call tests\RUN_STEP62_RTL_SIM_OSS_CAD.cmd
if errorlevel 1 (echo [STOP] RTL check FAILED. Do not synthesize.& exit /b 1)
echo [PASS] STEP62 pre-build checks complete. Gowin build still required.
endlocal
