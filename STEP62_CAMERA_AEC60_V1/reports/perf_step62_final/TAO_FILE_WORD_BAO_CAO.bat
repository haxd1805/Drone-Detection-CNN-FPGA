@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo ========================================================================
echo   TAO FILE WORD (.DOCX) BAO CAO HIEU NANG LUAN VAN STEP62
echo ========================================================================
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0make_docx.ps1" -MdPath "%~dp0BAO_CAO_PHAN_TICH_HIEU_NANG_LUAN_VAN.md" -OutDocx "%~dp0BAO_CAO_PHAN_TICH_HIEU_NANG_LUAN_VAN.docx"
echo.
echo [HOAN TAT] Da tao file Word tai:
echo   %~dp0BAO_CAO_PHAN_TICH_HIEU_NANG_LUAN_VAN.docx
echo.
pause
