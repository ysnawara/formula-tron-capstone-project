#!/bin/bash
# Formula-Tron - One-Time Setup for Mac (M1/M2/M3/Intel)
# Double-click this file to run, or run from Terminal: ./SETUP_OneTime_Mac.command

clear
echo "========================================"
echo "   Formula-Tron - ONE-TIME SETUP (Mac)"
echo "========================================"
echo ""
echo "   Run this ONCE to set up your VM."
echo "   After setup, use RUN_Simulation_Mac.command"
echo ""

# Get the directory where this script is located
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# Check if running on Mac
if [[ "$(uname)" != "Darwin" ]]; then
    echo "[ERROR] This script is for macOS only!"
    echo "        For Windows, use SETUP_OneTime.bat"
    echo "        For Linux, use ./setup_from_scratch.sh"
    read -p "Press Enter to exit..."
    exit 1
fi

echo "This project requires Ubuntu 20.04 with ROS 2 Foxy."
echo "On Mac, you need to run Ubuntu in a Virtual Machine."
echo ""
echo "========================================"
echo "   SETUP OPTIONS"
echo "========================================"
echo ""
echo "1. UTM (Recommended for Apple Silicon M1/M2/M3)"
echo "2. Parallels Desktop"
echo "3. VMware Fusion"
echo "4. VirtualBox (Intel Macs only)"
echo ""

# Check for Apple Silicon vs Intel
ARCH=$(uname -m)
if [[ "$ARCH" == "arm64" ]]; then
    echo "[INFO] Detected Apple Silicon (M1/M2/M3)"
    echo ""
    echo "========================================"
    echo "   RECOMMENDED: UTM + Ubuntu 20.04 ARM64"
    echo "========================================"
    echo ""
    echo "Step 1: Install UTM"
    echo "   - Download from: https://mac.getutm.app/"
    echo "   - Or install via Homebrew: brew install --cask utm"
    echo ""
    echo "Step 2: Download Ubuntu 20.04 ARM64"
    echo "   - Server: https://cdimage.ubuntu.com/releases/20.04/release/"
    echo "   - Look for: ubuntu-20.04.X-live-server-arm64.iso"
    echo ""
    echo "Step 3: Create VM in UTM"
    echo "   - Click '+' to create new VM"
    echo "   - Select 'Virtualize' > 'Linux'"
    echo "   - Browse to the Ubuntu ISO"
    echo "   - Give it 4GB+ RAM, 2+ CPU cores, 40GB+ disk"
    echo "   - Enable 'Open GL' in Display settings"
    echo ""
    echo "Step 4: Install Ubuntu"
    echo "   - Boot the VM and follow Ubuntu installer"
    echo "   - After install, run: sudo apt install ubuntu-desktop"
    echo "   - Reboot the VM"
    echo ""
else
    echo "[INFO] Detected Intel Mac"
    echo ""
    echo "========================================"
    echo "   RECOMMENDED: VirtualBox + Ubuntu 20.04"
    echo "========================================"
    echo ""
    echo "Step 1: Install VirtualBox"
    echo "   - Download from: https://www.virtualbox.org/"
    echo ""
    echo "Step 2: Download Ubuntu 20.04 Desktop"
    echo "   - https://releases.ubuntu.com/20.04/"
    echo "   - Get: ubuntu-20.04.X-desktop-amd64.iso"
    echo ""
    echo "Step 3: Create VM"
    echo "   - 4GB+ RAM, 2+ CPU cores, 40GB+ disk"
    echo "   - Enable 3D acceleration in Display settings"
    echo ""
fi

echo "Step 5: Share the Formula-Tron folder with the VM"
echo "   - In UTM: Settings > Sharing > Browse to this folder"
echo "   - In VirtualBox: Settings > Shared Folders > Add this folder"
echo ""
echo "Step 6: Inside Ubuntu VM, run:"
echo "   cd /path/to/Formula-Tron"
echo "   chmod +x scripts/setup_from_scratch.sh"
echo "   ./scripts/setup_from_scratch.sh"
echo ""
echo "========================================"
echo ""

# Offer to open UTM download page
read -p "Would you like to open the UTM download page? (y/n): " OPEN_UTM
if [[ "$OPEN_UTM" =~ ^[Yy]$ ]]; then
    open "https://mac.getutm.app/"
fi

# Offer to open Ubuntu download page
read -p "Would you like to open the Ubuntu 20.04 download page? (y/n): " OPEN_UBUNTU
if [[ "$OPEN_UBUNTU" =~ ^[Yy]$ ]]; then
    if [[ "$ARCH" == "arm64" ]]; then
        open "https://cdimage.ubuntu.com/releases/20.04/release/"
    else
        open "https://releases.ubuntu.com/20.04/"
    fi
fi

echo ""
echo "========================================"
echo "   Quick Reference"
echo "========================================"
echo ""
echo "Once Ubuntu VM is set up and Formula-Tron folder is shared:"
echo ""
echo "   # First time setup (in Ubuntu terminal):"
echo "   cd /media/sf_Formula-Tron  # or wherever you mounted it"
echo "   chmod +x scripts/*.sh"
echo "   ./scripts/setup_from_scratch.sh"
echo ""
echo "   # To run simulation:"
echo "   ./scripts/run_simulation.sh"
echo ""
echo "========================================"
echo ""
read -p "Press Enter to exit..."

