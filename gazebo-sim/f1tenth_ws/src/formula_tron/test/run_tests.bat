@echo off
REM Run all Formula-Tron tests before simulation (Windows/WSL)

echo ==========================================
echo Formula-Tron Test Suite
echo ==========================================

REM Get workspace root
cd /d "%~dp0\..\.."
set WS_ROOT=%CD%

REM Source ROS 2 (in WSL)
wsl bash -c "source /opt/ros/foxy/setup.bash && cd %WS_ROOT% && colcon build --packages-select formula_tron && source install/setup.bash && pytest src/formula_tron/test/ -v"

if %ERRORLEVEL% EQU 0 (
    echo.
    echo ==========================================
    echo All tests passed!
    echo ==========================================
    exit /b 0
) else (
    echo.
    echo ==========================================
    echo Tests failed! Fix errors before running simulation.
    echo ==========================================
    exit /b 1
)
