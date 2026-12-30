@echo off
title UET NCKH 2026 - SIMLAB (mo phong quy mo lon sat mode REAL)
cd /d "%~dp0"
python -c "import PyQt6, serial" 2>nul
if %errorlevel% neq 0 (
    echo [INFO] Dang cai thu vien phu thuoc (PyQt6, pyserial)...
    python -m pip install PyQt6 pyserial
)
python sim_lab.py
if %errorlevel% neq 0 (
    echo.
    echo [ERROR] SIMLAB ket thuc voi ma loi %errorlevel%.
    pause
)
