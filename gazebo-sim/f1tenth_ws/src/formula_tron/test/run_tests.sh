#!/bin/bash
# Run all Formula-Tron tests before simulation

set -e  # Exit on error

echo "=========================================="
echo "Formula-Tron Test Suite"
echo "=========================================="

# Get workspace root (assuming script is in test/)
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WS_ROOT="$( cd "$SCRIPT_DIR/../.." && pwd )"

cd "$WS_ROOT"

# Source ROS 2
source /opt/ros/foxy/setup.bash

# Build package
echo ""
echo "Building formula_tron package..."
colcon build --packages-select formula_tron --cmake-args -DCMAKE_BUILD_TYPE=Release

# Source workspace
source install/setup.bash

# Run tests
echo ""
echo "Running tests..."
pytest src/formula_tron/test/ -v --tb=short

# Check results
if [ $? -eq 0 ]; then
    echo ""
    echo "=========================================="
    echo "✅ All tests passed!"
    echo "=========================================="
    exit 0
else
    echo ""
    echo "=========================================="
    echo "❌ Tests failed! Fix errors before running simulation."
    echo "=========================================="
    exit 1
fi
