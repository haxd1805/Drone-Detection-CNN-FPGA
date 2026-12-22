@echo off
setlocal
cd /d "%~dp0"
set "RTL=..\gowin_project\UAV_CNN_PRIMER25K_V2_BOARD_STEP4\src\ov5640_init_table_v83.v"
where iverilog >nul 2>nul
if errorlevel 1 (echo [FAIL] iverilog not found. Open OSS CAD Suite environment.& exit /b 1)
iverilog -g2012 -s tb_step62_aec_table -o tb_step62_aec_table.vvp tb_step62_aec_table.v "%RTL%"
if errorlevel 1 (echo [FAIL] Icarus compile& exit /b 1)
vvp tb_step62_aec_table.vvp
if errorlevel 1 (echo [FAIL] Icarus runtime& exit /b 1)
echo [PASS] STEP62 camera table RTL simulation
endlocal
