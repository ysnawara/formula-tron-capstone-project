#!/bin/bash
# ============================================================
# Formula-Tron: Complete Setup Script
# ============================================================
# Run this on a FRESH Ubuntu 20.04 installation (WSL2 or native)
# 
# INSTRUCTIONS:
#   1. Open Ubuntu 20.04 from Start Menu
#   2. Navigate to the Formula-Tron folder:
#      cd /mnt/c/Users/YOUR_USERNAME/Desktop/newTrial/Formula-Tron
#   3. Run:
#      chmod +x scripts/setup_from_scratch.sh && ./scripts/setup_from_scratch.sh
# ============================================================

set -e  # Exit on any error

echo "========================================"
echo "  Formula-Tron Setup (From Scratch)"
echo "========================================"
echo ""
echo "This script will install:"
echo "  - ROS 2 Foxy"
echo "  - Gazebo 11"
echo "  - All required dependencies"
echo "  - Build the simulation workspace"
echo ""
echo "Estimated time: 15-30 minutes"
echo "========================================"
echo ""

# Get script directory and project root
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
PROJECT_DIR="$( cd "$SCRIPT_DIR/.." && pwd )"

# ============================================================
# PRE-CHECK: Verify Ubuntu 20.04
# ============================================================
echo "[PRE-CHECK] Verifying Ubuntu version..."
if ! grep -q "20.04" /etc/os-release 2>/dev/null; then
    echo ""
    echo "========================================"
    echo "  ERROR: Wrong Ubuntu Version!"
    echo "========================================"
    echo ""
    echo "This project REQUIRES Ubuntu 20.04 (Focal Fossa)"
    echo ""
    echo "Your version:"
    cat /etc/os-release | grep PRETTY_NAME
    echo ""
    echo "To fix this:"
    echo "  1. Open PowerShell as Admin"
    echo "  2. Run: wsl --unregister Ubuntu"
    echo "  3. Install Ubuntu 20.04 from Microsoft Store"
    echo ""
    exit 1
fi
echo "[OK] Ubuntu 20.04 detected"

# ============================================================
# PRE-CHECK: Fix line endings (Windows creates CRLF, Linux needs LF)
# ============================================================
echo "[PRE-CHECK] Fixing line endings..."

# Install dos2unix if available, otherwise use sed
if command -v dos2unix &> /dev/null; then
    find "$PROJECT_DIR" -name "*.sh" -exec dos2unix {} \; 2>/dev/null || true
    find "$PROJECT_DIR" -name "*.py" -exec dos2unix {} \; 2>/dev/null || true
else
    find "$PROJECT_DIR" -name "*.sh" -exec sed -i 's/\r$//' {} \; 2>/dev/null || true
    find "$PROJECT_DIR" -name "*.py" -exec sed -i 's/\r$//' {} \; 2>/dev/null || true
fi
echo "[OK] Line endings fixed"

echo ""
read -p "Press ENTER to start installation (Ctrl+C to cancel)..."
echo ""

# ============================================================
# STEP 1: System Update
# ============================================================
echo ""
echo "[1/9] Updating system packages..."
sudo apt update && sudo apt upgrade -y

# ============================================================
# STEP 2: Set Locale (Required for ROS 2)
# ============================================================
echo ""
echo "[2/9] Setting up locale..."
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# ============================================================
# STEP 3: Install Prerequisites
# ============================================================
echo ""
echo "[3/9] Installing prerequisites..."
sudo apt install -y \
    software-properties-common \
    curl \
    gnupg \
    lsb-release \
    wget \
    git \
    python3-pip

# ============================================================
# STEP 4: Add ROS 2 Repository
# ============================================================
echo ""
echo "[4/9] Adding ROS 2 Foxy repository..."

# Add ROS 2 GPG key
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

# Add repository to sources list
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update

# ============================================================
# STEP 5: Install ROS 2 Foxy Desktop (includes Gazebo)
# ============================================================
echo ""
echo "[5/9] Installing ROS 2 Foxy Desktop..."
echo "      (This takes 10-20 minutes, please wait...)"
sudo apt install -y ros-foxy-desktop

# ============================================================
# STEP 6: Install Additional ROS 2 Packages
# ============================================================
echo ""
echo "[6/9] Installing additional ROS 2 packages..."

# All in one command to be faster
sudo apt install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-foxy-ackermann-msgs \
    ros-foxy-gazebo-ros-pkgs \
    ros-foxy-gazebo-ros \
    ros-foxy-cv-bridge \
    ros-foxy-image-transport \
    ros-foxy-tf2 \
    ros-foxy-tf2-ros \
    ros-foxy-xacro \
    ros-foxy-robot-state-publisher \
    ros-foxy-joint-state-publisher \
    ros-foxy-rqt-image-view \
    python3-opencv \
    python3-scipy \
    python3-pyqt5

# ============================================================
# STEP 7: Initialize rosdep
# ============================================================
echo ""
echo "[7/9] Initializing rosdep..."
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init || true  # May fail if already initialized
fi
rosdep update

# ============================================================
# STEP 8: Setup Shell Environment
# ============================================================
echo ""
echo "[8/9] Setting up shell environment..."

# Create a clean bashrc addition
BASHRC_MARKER="# >>> Formula-Tron ROS2 Setup >>>"
if ! grep -q "$BASHRC_MARKER" ~/.bashrc; then
    cat >> ~/.bashrc << 'BASHRC_CONTENT'

# >>> Formula-Tron ROS2 Setup >>>
# ROS 2 Foxy
source /opt/ros/foxy/setup.bash

# Gazebo environment (REQUIRED for materials/shaders)
if [ -f /usr/share/gazebo/setup.bash ]; then
    source /usr/share/gazebo/setup.bash
fi
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH}:/usr/share/gazebo-11/models"
export GAZEBO_RESOURCE_PATH="${GAZEBO_RESOURCE_PATH}:/usr/share/gazebo-11"

# WSL2 Graphics fixes (maximum compatibility)
if grep -qi microsoft /proc/version 2>/dev/null; then
    export MESA_GL_VERSION_OVERRIDE=3.3
    export LIBGL_ALWAYS_INDIRECT=0
    # Software rendering - prevents OpenGL crashes in WSL2
    # Comment out the next line if you have working GPU acceleration
    export LIBGL_ALWAYS_SOFTWARE=1
fi

# Colcon autocomplete
source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash 2>/dev/null || true
# <<< Formula-Tron ROS2 Setup <<<
BASHRC_CONTENT
    echo "[OK] Added ROS 2 environment to ~/.bashrc"
else
    echo "[OK] ROS 2 environment already in ~/.bashrc"
fi

# Source ROS 2 now for building
source /opt/ros/foxy/setup.bash

# ============================================================
# STEP 9: Build the Formula-Tron Workspace
# ============================================================
echo ""
echo "[9/9] Building Formula-Tron workspace..."

WS_DIR="$PROJECT_DIR/f1tenth_ws"

# Clean previous builds
echo "      Cleaning previous builds..."
rm -rf "$WS_DIR/build" "$WS_DIR/install" "$WS_DIR/log" 2>/dev/null || true

# Install dependencies via rosdep
echo "      Installing package dependencies..."
cd "$WS_DIR"
rosdep install -i --from-paths src --rosdistro foxy -y -r 2>/dev/null || true

# Build
echo "      Building (this takes 1-2 minutes)..."
colcon build --symlink-install

# Verify build succeeded
if [ ! -f "$WS_DIR/install/setup.bash" ]; then
    echo ""
    echo "========================================"
    echo "  ERROR: Build failed!"
    echo "========================================"
    echo "Please check the error messages above."
    exit 1
fi

echo ""
echo "========================================"
echo "========================================"
echo ""
echo "  SUCCESS! Setup Complete!"
echo ""
echo "========================================"
echo "========================================"
echo ""
echo "TO RUN THE SIMULATION:"
echo ""
echo "  Option 1 (Recommended): Double-click RUN_Simulation.bat in Windows"
echo ""
echo "  Option 2 (Terminal):"
echo "    1. CLOSE this terminal and open a NEW Ubuntu terminal"
echo "    2. Run these commands:"
echo ""
echo "       cd \"$PROJECT_DIR\""
echo "       ./scripts/run_simulation.sh"
echo ""
echo "========================================"
echo ""
echo "TROUBLESHOOTING:"
echo "  - If you see 'command not found': Open a NEW terminal"
echo "  - If Gazebo crashes: Run 'killall gzserver gzclient' and try again"
echo "  - If no GUI appears: Make sure WSLg is working (Windows 11)"
echo "    or install VcXsrv (Windows 10)"
echo ""
echo "========================================"

# Ask to run now
echo ""
read -p "Run simulation now? (y/n): " RUN_NOW
if [[ "$RUN_NOW" =~ ^[Yy]$ ]]; then
    echo ""
    echo "Starting simulation..."
    source ~/.bashrc
    cd "$PROJECT_DIR"
    exec ./scripts/run_simulation.sh
fi
