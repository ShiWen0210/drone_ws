#!/usr/bin/env bash
set -e

# Usage: ./run_lidar_and_rviz.sh [device] [baud]
DEVICE=${1:-/dev/ttyACM0}
BAUD=${2:-4000000}

WORKSPACE_DIR="$(cd "$(dirname "$0")/.." && pwd)"

echo "Sourcing ROS2..."
source /opt/ros/humble/setup.bash
if [ -f "$WORKSPACE_DIR/install/setup.bash" ]; then
  source "$WORKSPACE_DIR/install/setup.bash"
fi

echo "Launching unitree_lidar_ros2 with serial_port=${DEVICE}, baudrate=${BAUD}"
ros2 launch unitree_lidar_ros2 launch.py serial_port:="$DEVICE" baudrate:="$BAUD" &
LIDAR_PID=$!

sleep 2

RVIZ_CONF="$WORKSPACE_DIR/install/unitree_lidar_ros2/share/unitree_lidar_ros2/view.rviz"

if [ -n "$DISPLAY" ]; then
  if [ -f "$RVIZ_CONF" ]; then
    echo "DISPLAY found. Starting rviz2..."
    ros2 run rviz2 rviz2 -d "$RVIZ_CONF"
  else
    echo "Rviz config not found: $RVIZ_CONF"
    echo "You can run rviz2 manually and load the pointcloud topic '/unilidar/cloud'"
    wait $LIDAR_PID
  fi
else
  echo "No DISPLAY detected — skipping rviz2."
  echo "To view pointcloud remotely, enable X11 forwarding or run rviz on a GUI machine with this command:" 
  echo "  ssh -X user@jetson 'source /opt/ros/humble/setup.bash && source $WORKSPACE_DIR/install/setup.bash && ros2 run rviz2 rviz2 -d $RVIZ_CONF'"
  echo "Alternatively you can inspect messages locally:" 
  echo "  ros2 topic echo /unilidar/imu --once" 
  echo "  ros2 topic hz /unilidar/cloud" 
  wait $LIDAR_PID
fi
