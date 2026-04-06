@echo off
title Formula-Tron - Simulation
color 0B

echo.
echo ========================================
echo   Formula-Tron - RUN SIMULATION
echo ========================================
echo.

REM Check if Ubuntu-20.04 exists
wsl -d Ubuntu-20.04 -- echo "OK" >nul 2>&1
if %errorlevel% neq 0 (
    color 0C
    echo [ERROR] Ubuntu-20.04 not found!
    echo.
    echo Please run SETUP_OneTime.bat first, or install Ubuntu 20.04:
    echo   1. Open Microsoft Store
    echo   2. Search "Ubuntu 20.04"  
    echo   3. Click Install
    echo   4. Run SETUP_OneTime.bat
    echo.
    pause
    exit /b 1
)

echo [OK] Ubuntu-20.04 found
echo.
echo Starting simulation...
echo (This may take a moment on first run)
echo.
echo To STOP: Press Ctrl+C or close this window
echo.
echo ========================================
echo.

REM Convert Windows path to WSL path
for /f "usebackq delims=" %%i in (`wsl wslpath -a "%~dp0"`) do set "WSL_DIR=%%i"

REM Run simulation
wsl -d Ubuntu-20.04 -e bash -lc "cd \"%WSL_DIR%\" && ./scripts/run_simulation.sh"

echo.
echo ========================================
echo   Simulation ended
echo ========================================
echo.
pause

