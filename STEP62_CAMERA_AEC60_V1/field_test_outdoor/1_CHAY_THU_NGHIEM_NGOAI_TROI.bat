@echo off
title UAV FPGA - Outdoor Field Test 3 Mbps Live Monitor (Camera + UART Log)
cd /d "%~dp0"
echo ========================================================================
echo   TRINH GIAM SAT FIELD TEST TOC DO CAO 3 Mbps (CAMERA + UART LOG)
echo ========================================================================
echo   - Dung cho firmware: UAV_CNN_PRIMER25K_V2_BOARD_TFT_ST7735_FAST_FIELDTEST.fs
echo   - Tu dong nhan dung cong COM UART Channel B (Tang Primer 25K) @ 3.000.000 baud
echo   - Phim [1]     : Dang quay CANH CO UAV (Tinh Detection Rate %%)
echo   - Phim [2]     : Dang quay KHONG UAV - Nen troi/cay/nha (Tinh Bao gia)
echo   - Phim [SPACE] : Tam dung dem khi dang di chuyen / doi goc
echo   - Phim [S]     : Danh dau luu anh dep vao best_fig9/ (cho Fig. 9)
echo   - Phim [Q]     : Ket thuc va xuat bang tong hop bao cao
echo ========================================================================
py field_test_live_monitor.py --mode serial --port AUTO --baud 3000000 --scale 4
pause
