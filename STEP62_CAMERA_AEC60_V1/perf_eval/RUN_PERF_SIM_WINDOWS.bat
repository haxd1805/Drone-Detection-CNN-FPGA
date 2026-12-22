@echo off
setlocal
set "OSS=C:\oss-cad-suite-windows-x64-20260223\oss-cad-suite"
set "PATH=%OSS%\bin;%OSS%\lib;%PATH%"
set "STEP62=C:\FPGA\Projects\UAV_CNN_RETRAIN_V2\STEP62_CAMERA_AEC60_V1"
set "SRC=%STEP62%\gowin_project\UAV_CNN_PRIMER25K_V2_BOARD_STEP4\src"
set "RPT=%STEP62%\reports\perf_step62_final"

echo ============================================================================
echo [STEP62 PERF EVAL] Hien thi bang ket qua P1 - P5 da luu san:
echo   Thu muc: %RPT%
echo ============================================================================
echo.
echo --- P1: CNN LAYER LATENCY (PERF_01_CNN_LAYER_LATENCY.csv) ---
type "%RPT%\PERF_01_CNN_LAYER_LATENCY.csv"
echo.
echo --- P1b: CNN STATE BREAKDOWN (PERF_01_CNN_STATE_BREAKDOWN.csv) ---
type "%RPT%\PERF_01_CNN_STATE_BREAKDOWN.csv"
echo.
echo --- P2: END-TO-END TIMELINE (PERF_02_END_TO_END_TIMELINE.csv) ---
type "%RPT%\PERF_02_END_TO_END_TIMELINE.csv"
echo.
echo ============================================================================
echo Ban co muon chay lai mo phong Icarus Verilog (P1 ~1.5 phut) ngay bay gio?
echo (Nhan Y de chay mo phong truc tiep, nhan N de thoat)
set /p RUNSIM="Chon [Y/N]: "
if /I not "%RUNSIM%"=="Y" goto :eof

echo.
echo [1/2] Dang bien dich tb_perf_cnn_layer.v voi iverilog (OSS CAD Suite)...
iverilog -g2012 -o "%TEMP%\tb_p1_step62.vvp" "%STEP62%\perf_eval\p1_cnn_layer\tb_perf_cnn_layer.v" "%SRC%\uav_cnn_pingpong_4mac_packed_moderate_v1.v"
if errorlevel 1 (
    echo Loi bien dich!
    pause
    exit /b 1
)

echo [2/2] Dang chay mo phong CNN 1 tile (khoang 60-90 giay)...
pushd "%SRC%"
vvp -n "%TEMP%\tb_p1_step62.vvp" "+INPUT=C:\FPGA\Projects\UAV_CNN_RETRAIN_V2\training\reports\milestone_D_moderate_full_bitexact_41\input_train.hex" "+CSV=%TEMP%\p1_layers.csv" "+STATECSV=%TEMP%\p1_states.csv" "+HEADOUT=%TEMP%\p1_head.hex" "+LABEL=live_check"
popd
echo.
type "%TEMP%\p1_layers.csv"
echo.
pause
