#!/bin/bash
# Formula-Tron Simulation Runner
# Usage: ./scripts/run_simulation.sh

# Stop on error
set -e

echo "========================================"
echo "   F1Tenth Foxy Sim Runner"
echo "========================================"

# Get script directory and project root
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
PROJECT_DIR="$( cd "$SCRIPT_DIR/.." && pwd )"

# 1. Check for ROS 2 Foxy (Strict Requirement)
if [ -f "/opt/ros/foxy/setup.bash" ]; then
    source /opt/ros/foxy/setup.bash
    echo "[OK] Sourced ROS 2 Foxy"
else
    echo "[ERROR] ROS 2 Foxy not found!"
    echo "        This project strictly requires Ubuntu 20.04 and ROS 2 Foxy."
    echo "        Please run ./scripts/setup_from_scratch.sh first."
    exit 1
fi

# 2. Source Gazebo environment (CRITICAL - fixes shader/material errors)
if [ -f "/usr/share/gazebo/setup.bash" ]; then
    source /usr/share/gazebo/setup.bash
    echo "[OK] Sourced Gazebo environment"
else
    echo "[WARN] Gazebo setup.bash not found, setting paths manually..."
fi

# Ensure Gazebo paths are set
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH}:/usr/share/gazebo-11/models"
export GAZEBO_RESOURCE_PATH="${GAZEBO_RESOURCE_PATH}:/usr/share/gazebo-11"
export GAZEBO_PLUGIN_PATH="${GAZEBO_PLUGIN_PATH}:/opt/ros/foxy/lib"

# 3. WSL2 Graphics Setup
# Detect if running in WSL
if grep -qi microsoft /proc/version 2>/dev/null; then
    echo "[INFO] WSL2 detected, configuring graphics..."
    
    # For WSLg (Windows 11) - should work automatically
    # For older setups or Windows 10 with VcXsrv:
    if [ -z "$DISPLAY" ]; then
        # Try WSLg first (Windows 11)
        if [ -d "/mnt/wslg" ]; then
            export DISPLAY=:0
            echo "[OK] WSLg detected, using DISPLAY=:0"
        else
            # Windows 10 with VcXsrv
            export DISPLAY=$(cat /etc/resolv.conf | grep nameserver | awk '{print $2}'):0
            echo "[INFO] Set DISPLAY=$DISPLAY (for VcXsrv)"
        fi
    fi
    
    # Software rendering - most compatible for WSL2
    # This prevents OpenGL crashes on systems without proper GPU passthrough
    # Comment out the next line if you have working GPU acceleration for better performance
    export LIBGL_ALWAYS_SOFTWARE=1
    echo "[INFO] Using software rendering (maximum compatibility)"
    
    # Mesa OpenGL fixes for WSL2
    export MESA_GL_VERSION_OVERRIDE=3.3
    export LIBGL_ALWAYS_INDIRECT=0
fi

# 4. Go to workspace
WS_DIR="$PROJECT_DIR/f1tenth_ws"
cd "$WS_DIR"

# 4.1 Normalize line endings (WSL/Windows fix)
echo "[INFO] Normalizing line endings (CRLF -> LF) for scripts..."
find "$WS_DIR/src/f1tenth_gazebo_sim/f1tenth_gazebo_sim" -maxdepth 1 -type f -name "*.py" -exec sed -i 's/\r$//' {} + 2>/dev/null || true
find "$SCRIPT_DIR" -maxdepth 1 -type f -name "*.sh" -exec sed -i 's/\r$//' {} + 2>/dev/null || true

# 5. Clean Slate (Force Rebuild)
echo "[INFO] Cleaning previous builds to ensure updates..."
rm -rf build/ install/ log/

# 6. Check & Install Dependencies
echo "[INFO] Checking for missing dependencies..."
if command -v rosdep &> /dev/null; then
    if [ -d "/etc/ros/rosdep/sources.list.d" ]; then
        rosdep install -i --from-paths src --rosdistro foxy -y -r 2>/dev/null || true
    fi
fi

# 6.1 Install Python dependencies for real car code (scipy, PyQt5)
# Only install if not already present (avoids sudo prompt every time)
NEED_INSTALL=0
dpkg -s python3-scipy &>/dev/null || NEED_INSTALL=1
dpkg -s python3-pyqt5 &>/dev/null || NEED_INSTALL=1
if [ $NEED_INSTALL -eq 1 ]; then
    echo "[INFO] Installing Python dependencies (scipy, PyQt5)..."
    sudo apt install -y python3-scipy python3-pyqt5 2>/dev/null || pip3 install scipy PyQt5 2>/dev/null || true
else
    echo "[OK] Python dependencies already installed"
fi

# 7. Build
echo "[INFO] Building workspace..."
colcon build --symlink-install

# 8. Source workspace
source install/setup.bash

# 9. Add workspace models to Gazebo path
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH}:${WS_DIR}/install/f1tenth_gazebo_sim/share/f1tenth_gazebo_sim/models"

# 10. Kill any existing Gazebo instances (prevents conflicts)
echo "[INFO] Cleaning up any existing Gazebo processes..."
killall -9 gzserver gzclient 2>/dev/null || true
sleep 1

# 11. Configure Gazebo window size (1680x1050)
echo "[INFO] Configuring Gazebo window size..."
mkdir -p ~/.gazebo
cat > ~/.gazebo/gui.ini << 'GUIINI'
[geometry]
x=0
y=0
width=1680
height=1050

[rendering]
render_rate=30
GUIINI

# 12. Launch
echo "========================================"
echo "   Launching Autonomous Racing..."
echo "========================================"
echo "   Windows:"
echo "   - Gazebo (1680x1050) - Track simulation"
echo "   - Control GUI        - Real Car Dashboard"
echo "========================================"
echo "   Press Ctrl+C to stop."
echo ""
echo "   NOTE: First launch may take 30-60 seconds"
echo "         while Gazebo loads models."
echo "========================================"

# Use the proper autonomous_racing.launch.py which handles timing correctly
ros2 launch formula_tron sim_real_suite.launch.py
