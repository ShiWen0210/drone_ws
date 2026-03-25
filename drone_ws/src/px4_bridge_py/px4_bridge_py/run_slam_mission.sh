#!/usr/bin/env bash
set -euo pipefail
# Simple shell wrapper to run the Python mission runner with ROS2 environment sourced
# Usage: ./run_slam_mission.sh [--config path] [--connection conn] [--pose-topic topic]

ROOT_DIR="$(cd "$(dirname "$0")/../../.." && pwd)"
CONFIG_FILE="${ROOT_DIR}/config/mission_waypoints.yaml"
PY_RUNNER="${ROOT_DIR}/src/px4_bridge_py/px4_bridge_py/run_slam_mission.py"

if [ ! -f "${PY_RUNNER}" ]; then
  echo "ERROR: Python runner not found: ${PY_RUNNER}" >&2
  exit 2
fi

# Source ROS2 and workspace (if present)
if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1090
  source /opt/ros/humble/setup.bash
fi
if [ -f "${ROOT_DIR}/install/setup.bash" ]; then
  # shellcheck disable=SC1090
  source "${ROOT_DIR}/install/setup.bash"
fi

# Default: pass through args to Python runner, but supply default config if not provided
if printf '%s' "$@" | grep -q -- '--config'; then
  exec python3 "${PY_RUNNER}" "$@"
else
  exec python3 "${PY_RUNNER}" --config "${CONFIG_FILE}" "$@"
fi
