@echo off
title Formula-Tron - One-Time Setup
color 0A

echo.
echo ========================================
echo   Formula-Tron - ONE-TIME SETUP
echo ========================================
echo.
echo   Run this ONCE to install everything.
echo   After setup, use RUN_Simulation.bat
echo.
echo ========================================
echo.
echo This will install ROS 2 Foxy and all dependencies.
echo Estimated time: 15-30 minutes
echo.

REM Check if WSL is available
wsl --status >nul 2>&1
if %errorlevel% neq 0 (
    color 0C
    echo [ERROR] WSL is not installed!
    echo.
    echo Please run this command in PowerShell as Admin:
    echo   wsl --install
    echo.
    echo Then restart your computer and try again.
    echo.
    pause
    exit /b 1
)

REM Check if Ubuntu-20.04 exists
wsl -d Ubuntu-20.04 -- echo "OK" >nul 2>&1
if %errorlevel% neq 0 (
    color 0E
    echo [WARNING] Ubuntu-20.04 not found!
    echo.
    echo Available distros:
    wsl --list
    echo.
    echo To install Ubuntu 20.04:
    echo   1. Open Microsoft Store
    echo   2. Search "Ubuntu 20.04"
    echo   3. Click Install
    echo.
    echo Or run in PowerShell:
    echo   wsl --install -d Ubuntu-20.04
    echo.
    pause
    exit /b 1
)

echo [OK] Ubuntu-20.04 found
echo.
echo Press any key to start setup (or close this window to cancel)...
pause >nul

echo.
echo [INFO] Starting setup in WSL2...
echo [INFO] This window will stay open. Please wait...
echo.

REM Convert Windows path to WSL path
for /f "usebackq delims=" %%i in (`wsl wslpath -a "%~dp0"`) do set "WSL_DIR=%%i"

REM Run setup script
wsl -d Ubuntu-20.04 -e bash -lc "cd \"%WSL_DIR%\" && sed -i 's/\r$//' scripts/*.sh && chmod +x scripts/*.sh && ./scripts/setup_from_scratch.sh"

echo.
echo ========================================
if %errorlevel% equ 0 (
    color 0A
    echo   Setup completed!
    echo.
    echo   To run the simulation:
    echo   Double-click RUN_Simulation.bat
) else (
    color 0C
    echo   Setup encountered an error.
    echo   Please check the messages above.
)
echo ========================================
echo.
pause

