#!/bin/bash
# Formula-Tron - Run Simulation for Mac
# Double-click this file to run, or run from Terminal: ./RUN_Simulation_Mac.command

clear
echo "========================================"
echo "   Formula-Tron - RUN SIMULATION (Mac)"
echo "========================================"
echo ""

# Check if running on Mac
if [[ "$(uname)" != "Darwin" ]]; then
    echo "[ERROR] This script is for macOS only!"
    echo "        For Windows, use RUN_Simulation.bat"
    echo "        For Linux, use ./run_simulation.sh"
    read -p "Press Enter to exit..."
    exit 1
fi

echo "This simulation runs inside an Ubuntu 20.04 Virtual Machine."
echo ""
echo "========================================"
echo "   HOW TO RUN"
echo "========================================"
echo ""
echo "1. Open your VM application (UTM, VirtualBox, etc.)"
echo ""
echo "2. Start your Ubuntu 20.04 VM"
echo ""
echo "3. Inside Ubuntu, open a Terminal and run:"
echo ""
echo "   cd /path/to/Formula-Tron"
echo "   ./scripts/run_simulation.sh"
echo ""
echo "========================================"
echo ""

# Check for common VM apps and offer to open them
echo "Checking for installed VM applications..."
echo ""

VM_FOUND=false

# Check for UTM
if [ -d "/Applications/UTM.app" ]; then
    echo "[FOUND] UTM"
    VM_FOUND=true
    read -p "Would you like to open UTM? (y/n): " OPEN_UTM
    if [[ "$OPEN_UTM" =~ ^[Yy]$ ]]; then
        open -a UTM
        echo ""
        echo "UTM is opening..."
        echo "Start your Ubuntu 20.04 VM, then run ./run_simulation.sh inside it."
    fi
fi

# Check for Parallels
if [ -d "/Applications/Parallels Desktop.app" ]; then
    echo "[FOUND] Parallels Desktop"
    VM_FOUND=true
    read -p "Would you like to open Parallels? (y/n): " OPEN_PARALLELS
    if [[ "$OPEN_PARALLELS" =~ ^[Yy]$ ]]; then
        open -a "Parallels Desktop"
    fi
fi

# Check for VMware Fusion
if [ -d "/Applications/VMware Fusion.app" ]; then
    echo "[FOUND] VMware Fusion"
    VM_FOUND=true
    read -p "Would you like to open VMware Fusion? (y/n): " OPEN_VMWARE
    if [[ "$OPEN_VMWARE" =~ ^[Yy]$ ]]; then
        open -a "VMware Fusion"
    fi
fi

# Check for VirtualBox
if [ -d "/Applications/VirtualBox.app" ]; then
    echo "[FOUND] VirtualBox"
    VM_FOUND=true
    read -p "Would you like to open VirtualBox? (y/n): " OPEN_VBOX
    if [[ "$OPEN_VBOX" =~ ^[Yy]$ ]]; then
        open -a VirtualBox
    fi
fi

if [ "$VM_FOUND" = false ]; then
    echo "[WARNING] No VM application found!"
    echo ""
    echo "Please install one of the following:"
    echo "  - UTM (recommended for M1/M2/M3): https://mac.getutm.app/"
    echo "  - VirtualBox (Intel Macs): https://www.virtualbox.org/"
    echo ""
    read -p "Would you like to open the UTM download page? (y/n): " OPEN_UTM
    if [[ "$OPEN_UTM" =~ ^[Yy]$ ]]; then
        open "https://mac.getutm.app/"
    fi
fi

echo ""
echo "========================================"
echo "   REMINDER"
echo "========================================"
echo ""
echo "Inside Ubuntu VM terminal:"
echo ""
echo "   # Navigate to the shared folder"
echo "   cd /path/to/Formula-Tron"
echo ""
echo "   # Run the simulation"
echo "   ./scripts/run_simulation.sh"
echo ""
echo "   # If first time, run setup first:"
echo "   ./scripts/setup_from_scratch.sh"
echo ""
echo "========================================"
echo ""
read -p "Press Enter to exit..."

