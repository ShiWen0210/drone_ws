#!/usr/bin/env bash
set -e

# Usage: ./run_all.sh [device] [baud] [takeoff_alt] [hover_time]
DEVICE=${1:-/dev/ttyUSB0}
BAUD=${2:-921600}
TAKEOFF_ALT=${3:-2.0}
HOVER_TIME=${4:-3.0}

WORKSPACE_DIR="$(cd "$(dirname "$0")/.." && pwd)"

echo "Sourcing ROS2..."
source /opt/ros/humble/setup.bash

cd "$WORKSPACE_DIR"
if [ -f install/setup.bash ]; then
  source install/setup.bash
fi

echo "Starting px4_bridge (C++)..."
ros2 run px4_bridge px4_bridge_node &
PX4_BRIDGE_PID=$!

echo "Starting px4_bridge_py (MAVSDK bridge)..."
ros2 run px4_bridge_py px4_bridge_py "$DEVICE" "$BAUD" &
PX4_BRIDGE_PY_PID=$!

echo "Starting slam_toolbox..."
ros2 run slam_toolbox async_slam_toolbox_node &
SLAM_PID=$!

sleep 2

echo "Running mission: takeoff ${TAKEOFF_ALT}m, hover ${HOVER_TIME}s"
ros2 run px4_bridge_py px4_mission "$DEVICE" "$BAUD" "$TAKEOFF_ALT" "$HOVER_TIME"

echo "Mission finished — shutting down background processes"
kill $PX4_BRIDGE_PID $PX4_BRIDGE_PY_PID $SLAM_PID 2>/dev/null || true
wait 2>/dev/null || true

echo "All done"
