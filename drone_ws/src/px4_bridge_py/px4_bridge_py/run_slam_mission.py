#!/usr/bin/env python3
"""
run_slam_mission.py

读取一个 YAML 配置文件（默认 `drone_ws/config/mission_waypoints.yaml`），
按顺序对每个航点调用 `slam_position_controller.py`。

注意：当前实现为每个航点启动一次 `slam_position_controller.py`（脚本会进行起飞/到位/降落），
适合逐点测试。若想在一次连接中连续航点移动，需要将控制逻辑合并到单个长期运行的控制器中。
"""

import argparse
import os
import subprocess
import sys
import yaml

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_WS = os.path.abspath(os.path.join(THIS_DIR, '..', '..', '..'))
DEFAULT_CONFIG = os.path.join(ROOT_WS, 'config', 'mission_waypoints.yaml')
CONTROLLER = os.path.join(THIS_DIR, 'slam_position_controller.py')


def load_config(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def run_one(connection, pose_topic, x, y, z, kp, vel_max, hold_time):
    cmd = [
        sys.executable,
        CONTROLLER,
        '--connection', connection,
        '--pose-topic', pose_topic,
        '--target_x', str(x),
        '--target_y', str(y),
        '--target_z', str(z),
        '--kp', str(kp),
        '--vel-max', str(vel_max),
        '--hold-time', str(hold_time),
    ]
    print('Running:', ' '.join(cmd))
    res = subprocess.run(cmd)
    return res.returncode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=DEFAULT_CONFIG, help='YAML config path')
    parser.add_argument('--connection', default=None, help='Override connection string')
    parser.add_argument('--pose-topic', default='/slam_toolbox/pose', help='SLAM pose topic')
    args = parser.parse_args()

    cfg = load_config(args.config)
    connection = args.connection or cfg.get('connection')
    if not connection:
        print('Connection string required (either in config or via --connection)')
        return

    height = cfg.get('height', 1.0)
    hold_time = cfg.get('hold_time', 5.0)
    kp = cfg.get('kp', 0.8)
    vel_max = cfg.get('vel_max', 1.0)
    waypoints = cfg.get('waypoints', [])

    if not waypoints:
        print('No waypoints found in config')
        return

    for idx, wp in enumerate(waypoints, start=1):
        if isinstance(wp, (list, tuple)) and len(wp) >= 2:
            x, y = float(wp[0]), float(wp[1])
            z = float(height)
        elif isinstance(wp, dict):
            x = float(wp.get('x', 0))
            y = float(wp.get('y', 0))
            z = float(wp.get('z', height))
        else:
            print('Invalid waypoint format:', wp)
            continue

        print(f'Waypoint {idx}: x={x} y={y} z={z}')
        rc = run_one(connection, args.pose_topic, x, y, z, kp, vel_max, hold_time)
        if rc != 0:
            print(f'Controller exited with code {rc} for waypoint {idx}, aborting')
            break


if __name__ == '__main__':
    main()
