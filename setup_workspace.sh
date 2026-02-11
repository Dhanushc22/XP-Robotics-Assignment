#!/bin/bash
# ============================================================================
# setup_workspace.sh — One-shot workspace build script
# ============================================================================
# Purpose: Source ROS 2 Humble, install dependencies, and build the workspace.
# Usage:   chmod +x setup_workspace.sh && ./setup_workspace.sh
# ============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${SCRIPT_DIR}"

echo "============================================="
echo " Vision-Based Pick & Place — Workspace Setup"
echo "============================================="

# --- 1. Source ROS 2 Humble ---
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
    echo "[✓] ROS 2 Humble sourced."
else
    echo "[✗] ROS 2 Humble not found at /opt/ros/humble/setup.bash"
    echo "    Please install ROS 2 Humble first."
    exit 1
fi

# --- 2. Install system dependencies ---
echo "[*] Installing system dependencies via rosdep..."
sudo apt update -qq
rosdep update --rosdistro=humble
cd "${WS_DIR}"
rosdep install --from-paths src --ignore-src -r -y

# --- 3. Install Python dependencies ---
echo "[*] Installing Python dependencies..."
pip3 install --quiet opencv-python numpy

# --- 4. Build the workspace ---
echo "[*] Building workspace with colcon..."
cd "${WS_DIR}"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# --- 5. Source the workspace ---
source "${WS_DIR}/install/setup.bash"
echo ""
echo "============================================="
echo " Build complete!"
echo " Source with:  source install/setup.bash"
echo " Launch with:  ros2 launch pick_place_bringup full_system.launch.py"
echo "============================================="
