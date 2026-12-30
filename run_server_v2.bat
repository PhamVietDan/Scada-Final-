@echo off
title UET NCKH 2026 - Central Multi-Robot Fleet Manager v2
echo ============================================================
echo   UET NCKH 2026 | CENTRAL MULTI-ROBOT FLEET MANAGER V2
echo   PyQt6 Modern Unified HMI & Algorithm Server
echo ============================================================
echo.
echo Dang kiem tra moi truong Python...

python -c "import PyQt6, serial, openpyxl" 2>nul
if %errorlevel% neq 0 (
    echo [INFO] Dang tu dong cai dat cac thu vien phu thuoc (PyQt6, pyserial, openpyxl)...
    python -m pip install PyQt6 pyserial openpyxl
) else (
    echo [OK] Moi truong Python da day du thu vien.
)

echo.
echo Dang khoi dong Software V2...
python main.py
if %errorlevel% neq 0 (
    echo.
    echo [ERROR] Ung dung ket thuc voi ma loi %errorlevel%.
)
pause
