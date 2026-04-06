@echo off
title Formula-Tron Control GUI
echo ========================================
echo  Formula-Tron - Launching Control GUI
echo ========================================
echo.
echo Starting WSL2 Ubuntu 20.04...
echo This will build the package and launch the GUI.
echo.

wsl -d Ubuntu-20.04 -- bash -c "source /opt/ros/foxy/setup.bash && cd \"$(wslpath '%~dp0formula_tron')\" && colcon build --packages-select formula_tron 2>&1 && source install/setup.bash && export DISPLAY=:0 && echo '' && echo '  GUI is launching...' && echo '' && ros2 run formula_tron control_gui"

if %ERRORLEVEL% neq 0 (
    echo.
    echo [ERROR] Something went wrong. Check the output above.
    echo Common fixes:
    echo   - Make sure WSL2 with Ubuntu 20.04 is installed
    echo   - Make sure ROS 2 Foxy is installed in WSL
    echo   - Run: pip3 install pyqtgraph casadi
)

echo.
pause
