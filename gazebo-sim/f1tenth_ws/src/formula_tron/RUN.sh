#!/bin/bash
# Formula-Tron startup script
# Handles building, environment setup, and launching the control system
# Note: If you encounter "bad interpreter" errors, fix line endings with: sed -i 's/\r$//' RUN.sh

set -e  # Exit on error

# Auto-fix Windows line endings on this script if present
SCRIPT_PATH="${BASH_SOURCE[0]}"
if [ -f "$SCRIPT_PATH" ]; then
    if grep -q $'\r' "$SCRIPT_PATH" 2>/dev/null; then
        echo "Fixing line endings on RUN.sh..."
        sed -i 's/\r$//' "$SCRIPT_PATH"
        exec bash "$SCRIPT_PATH" "$@"
        exit
    fi
fi

echo "========================================"
echo "   FORMULA-TRON"
echo "========================================"

# Determine script location and workspace root
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

if [[ "$SCRIPT_DIR" == */src/formula_tron ]]; then
    WS_ROOT="$(dirname $(dirname $SCRIPT_DIR))"
else
    echo "ERROR: Can't find workspace"
    echo "Expected path: <workspace>/src/formula_tron/"
    echo "Current path:  $SCRIPT_DIR"
    echo ""
    echo "Make sure your folder structure is:"
    echo "  ~/your_workspace/"
    echo "    └── src/"
    echo "        └── formula_tron/"
    echo "            ├── RUN.sh  <-- you are here"
    echo "            ├── formula_tron/"
    echo "            ├── launch/"
    echo "            └── ..."
    exit 1
fi

# Verify required Python package directory exists
if [ ! -d "$SCRIPT_DIR/formula_tron" ]; then
    echo "ERROR: Missing formula_tron/ Python package folder"
    echo "Expected: $SCRIPT_DIR/formula_tron/"
    exit 1
fi

echo "[1/5] Fixing line endings on Python files..."
# Fix Windows line endings on all Python files (prevents shebang issues)
find "$SCRIPT_DIR" -name "*.py" -exec sed -i 's/\r$//' {} \; 2>/dev/null || true
echo "  ✓ Line endings fixed"

echo "[2/5] Checking dependencies..."
# Check for required Python packages
MISSING_DEPS=""
python3 -c "import PyQt5" 2>/dev/null || MISSING_DEPS="$MISSING_DEPS python3-pyqt5"
python3 -c "import scipy" 2>/dev/null || MISSING_DEPS="$MISSING_DEPS python3-scipy"
python3 -c "import cv2" 2>/dev/null || MISSING_DEPS="$MISSING_DEPS python3-opencv"
python3 -c "import numpy" 2>/dev/null || MISSING_DEPS="$MISSING_DEPS python3-numpy"

if [ -n "$MISSING_DEPS" ]; then
    echo "  ⚠ Missing dependencies:$MISSING_DEPS"
    echo "  Installing..."
    sudo apt-get update && sudo apt-get install -y $MISSING_DEPS
    echo "  ✓ Dependencies installed"
else
    echo "  ✓ All dependencies present"
fi

echo "[3/5] Building..."
cd "$WS_ROOT"

# Source ROS 2 environment (try Foxy first, fallback to Humble)
if [ -f /opt/ros/foxy/setup.bash ]; then
    source /opt/ros/foxy/setup.bash
    echo "  Using ROS 2 Foxy"
elif [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
    echo "  Using ROS 2 Humble"
else
    echo "ERROR: No ROS 2 installation found in /opt/ros/"
    exit 1
fi

# Build the formula_tron package
if colcon build --packages-select formula_tron 2>&1 | tee /tmp/formula_tron_build.log; then
    echo "  ✓ Build done"
else
    echo "  Build failed, cleaning and trying again..."
    rm -rf build/formula_tron install/formula_tron log/
    if colcon build --packages-select formula_tron 2>&1 | tee /tmp/formula_tron_build.log; then
        echo "  ✓ Build done (after clean)"
    else
        echo ""
        echo "  ✗ Build failed! Check /tmp/formula_tron_build.log"
        echo "  Last 20 lines:"
        tail -20 /tmp/formula_tron_build.log
        exit 1
    fi
fi

echo "[4/5] Setting up environment..."

# Source F1TENTH workspace if available
if [ -f "/home/f1tenth1/f1tenth_ws/install/setup.bash" ]; then
    source /home/f1tenth1/f1tenth_ws/install/setup.bash
    echo "  ✓ F1TENTH workspace sourced"
fi

# Source Formula-Tron workspace
source "$WS_ROOT/install/setup.bash"
echo "  ✓ Environment ready"

echo "[5/5] Checking hardware..."

# Check for display (needed for GUI)
if [ -z "$DISPLAY" ]; then
    echo "  ⚠ No DISPLAY set - trying :0"
    export DISPLAY=:0
fi

# Verify VESC motor controller is running
if ros2 node list 2>/dev/null | grep -q "vesc"; then
    echo "  ✓ VESC already running"
else
    echo "  Starting VESC & Sensors..."
    ros2 launch formula_tron drivers.launch.py > /tmp/drivers.log 2>&1 &
    sleep 5
    if ros2 node list 2>/dev/null | grep -q "vesc"; then
        echo "  ✓ VESC started"
    else
        echo "  ⚠ VESC may not have started - check /tmp/drivers.log"
    fi
fi

# Verify RealSense camera is running
if ros2 topic list 2>/dev/null | grep -q "/camera/color/image_raw"; then
    echo "  ✓ Camera already running"
else
    echo "  Starting camera..."
    ros2 launch realsense2_camera rs_launch.py > /tmp/camera.log 2>&1 &
    sleep 5
    if ros2 topic list 2>/dev/null | grep -q "/camera/color/image_raw"; then
        echo "  ✓ Camera started"
    else
        echo "  ⚠ Camera may not have started - check /tmp/camera.log"
    fi
fi

echo ""
echo "========================================"
echo "   STARTING GUI"
echo "========================================"
echo "  Controls: W/A/S/D or Joystick"
echo "  Stop:     SPACE or RB button"
echo ""

# Disable error exit for the main app (so we can cleanup)
set +e
ros2 launch formula_tron start.launch.py
EXIT_CODE=$?

echo ""
if [ $EXIT_CODE -eq 0 ]; then
    echo "Done."
else
    echo "Exited with code $EXIT_CODE"
    echo ""
    echo "Troubleshooting:"
    echo "  - Build log: /tmp/formula_tron_build.log"
    echo "  - Driver log: /tmp/drivers.log"  
    echo "  - Camera log: /tmp/camera.log"
fi
