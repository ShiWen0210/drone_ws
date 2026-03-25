#!/usr/bin/env bash
set -euo pipefail

# Wrapper to run the PX4 spin test safely on Jetson
# Usage: run_spin_test.sh [device] [baud] [spin_time] [--force]

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
PY_SCRIPT="${ROOT_DIR}/src/px4_bridge_py/px4_bridge_py/px4_spin_test.py"

if [ ! -f "${PY_SCRIPT}" ]; then
  echo "ERROR: spin test script not found: ${PY_SCRIPT}" >&2
  exit 2
fi

# Source ROS2 and workspace overlays if present
if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1090
  source /opt/ros/humble/setup.bash
fi
if [ -f "${ROOT_DIR}/install/setup.bash" ]; then
  # shellcheck disable=SC1090
  source "${ROOT_DIR}/install/setup.bash"
fi

DEVICE="/dev/ttyUSB0"
BAUD=921600
SPIN_TIME=3.0
FORCE=0

if [ "$#" -ge 1 ]; then DEVICE="$1"; fi
if [ "$#" -ge 2 ]; then BAUD="$2"; fi
if [ "$#" -ge 3 ]; then SPIN_TIME="$3"; fi
if [ "$#" -ge 4 ] && [ "$4" = "--force" ]; then FORCE=1; fi

echo "Spin test: device=$DEVICE baud=$BAUD spin_time=$SPIN_TIME"

if [ "$FORCE" -ne 1 ]; then
  echo "安全提示：请先移除桨叶并确认测试区域无人员/易燃物。"
  read -r -p "确认已移除桨叶并准备好测试？输入 'yes' 继续：" CONFIRM
  if [ "$CONFIRM" != "yes" ]; then
    echo "未确认，已取消。"
    exit 1
  fi
fi

echo "运行： python3 ${PY_SCRIPT} ${DEVICE} ${BAUD} ${SPIN_TIME}"
python3 "${PY_SCRIPT}" "${DEVICE}" "${BAUD}" "${SPIN_TIME}"
