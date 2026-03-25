#!/usr/bin/env python3
"""
slam_mission_controller.py

Single-process mission controller:
- 读取 YAML 配置或命令行传入的航点列表
- 在一次 MAVSDK 连接中完成：起飞 -> 依次前往每个航点 -> 在最后一个航点降落

用法示例：
  python3 slam_mission_controller.py --connection udp://:14540 --config /home/jetson/Desktop/drone/drone_ws/config/mission_waypoints.yaml

注意：运行前请安装 `mavsdk`（pip3 install mavsdk）并确认飞控连通。
"""

import argparse
import asyncio
import threading
import time
import yaml
from typing import Optional, List, Tuple

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

try:
    from mavsdk import System
    from mavsdk.offboard import VelocityNedYaw
except Exception:
    System = None


class RosPoseReader:
    def __init__(self, topic: str):
        self._topic = topic
        self._lock = threading.Lock()
        self._pose = None
        self._node = None

    def start(self):
        def _spin():
            rclpy.init()
            node = Node('slam_pose_reader_mission')
            self._node = node

            def cb_pose(msg):
                try:
                    if hasattr(msg, 'pose') and hasattr(msg.pose, 'pose'):
                        p = msg.pose.pose.position
                    elif hasattr(msg, 'pose'):
                        p = msg.pose.position
                    else:
                        p = msg.pose.position
                except Exception:
                    p = msg.pose.position if hasattr(msg, 'pose') else None
                if p is not None:
                    with self._lock:
                        self._pose = (p.x, p.y, p.z)

            node.create_subscription(PoseWithCovarianceStamped, self._topic, cb_pose, 10)
            node.create_subscription(PoseStamped, self._topic, cb_pose, 10)

            try:
                rclpy.spin(node)
            except Exception:
                pass
            finally:
                try:
                    node.destroy_node()
                except Exception:
                    pass
                rclpy.shutdown()

        t = threading.Thread(target=_spin, daemon=True)
        t.start()

    def get_pose(self) -> Optional[Tuple[float, float, float]]:
        with self._lock:
            return self._pose


async def mission_run(connection: str, pose_topic: str, waypoints: List[Tuple[float, float, float]], kp: float, vel_max: float, tol: float, hold_time: float):
    if System is None:
        print('MAVSDK Python not found. Install via: pip3 install mavsdk')
        return

    drone = System()
    print('Connecting to', connection)
    await drone.connect(system_address=connection)

    async for state in drone.core.connection_state():
        if state.is_connected:
            print('Drone connected')
            break

    print('Waiting for telemetry health...')
    async for health in drone.telemetry.health():
        if health.is_gyrometer_calibration_ok and health.is_global_position_ok:
            break
        await asyncio.sleep(0.5)

    print('Arming...')
    await drone.action.arm()

    print('Taking off to first altitude')
    # takeoff to first waypoint z
    first_z = waypoints[0][2]
    try:
        await drone.action.set_takeoff_altitude(abs(first_z))
    except Exception:
        pass
    await drone.action.takeoff()
    await asyncio.sleep(5)

    # offboard start
    await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
    try:
        await drone.offboard.start()
    except Exception as e:
        print('Failed to start offboard:', e)
        await drone.action.land()
        return

    pose_reader = RosPoseReader(pose_topic)
    pose_reader.start()

    try:
        for i, wp in enumerate(waypoints, start=1):
            tx, ty, tz = wp
            print(f'Navigating to waypoint {i}: ({tx}, {ty}, {tz})')
            reached = False
            reached_since = None
            while True:
                current = pose_reader.get_pose()
                if current is None:
                    print('Waiting for SLAM pose...')
                    await asyncio.sleep(0.2)
                    continue
                cx, cy, cz = current
                ex = tx - cx
                ey = ty - cy
                ez = tz - cz
                dist = (ex * ex + ey * ey + ez * ez) ** 0.5
                if dist < tol:
                    if not reached:
                        reached = True
                        reached_since = time.time()
                        print(f'Reached waypoint {i}, holding')
                    else:
                        if time.time() - reached_since >= hold_time:
                            print(f'Hold complete for waypoint {i}')
                            break
                    vx = 0.0
                    vy = 0.0
                    vz = 0.0
                else:
                    vx = kp * ex
                    vy = kp * ey
                    vz = kp * ez
                    mag = (vx * vx + vy * vy + vz * vz) ** 0.5
                    if mag > vel_max:
                        s = vel_max / mag
                        vx *= s
                        vy *= s
                        vz *= s

                # convert to NED (z down)
                try:
                    await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, vy, -vz, 0.0))
                except Exception:
                    pass
                await asyncio.sleep(0.2)

        print('Mission complete, stopping offboard and landing')
    finally:
        try:
            await drone.offboard.stop()
        except Exception:
            pass
        await drone.action.land()


def load_waypoints_from_config(path: str, default_height: float) -> List[Tuple[float, float, float]]:
    with open(path, 'r') as f:
        cfg = yaml.safe_load(f)
    wps = []
    for wp in cfg.get('waypoints', []):
        if isinstance(wp, (list, tuple)) and len(wp) >= 2:
            x, y = float(wp[0]), float(wp[1])
            z = float(cfg.get('height', default_height))
        elif isinstance(wp, dict):
            x = float(wp.get('x', 0))
            y = float(wp.get('y', 0))
            z = float(wp.get('z', cfg.get('height', default_height)))
        else:
            continue
        wps.append((x, y, z))
    return wps


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default='/home/jetson/Desktop/drone/drone_ws/config/mission_waypoints.yaml')
    parser.add_argument('--connection', default=None)
    parser.add_argument('--pose-topic', default='/slam_toolbox/pose')
    parser.add_argument('--kp', type=float, default=None)
    parser.add_argument('--vel-max', type=float, default=None)
    parser.add_argument('--tol', type=float, default=0.3)
    parser.add_argument('--hold-time', type=float, default=None)
    args = parser.parse_args()

    cfg = {}
    try:
        with open(args.config, 'r') as f:
            cfg = yaml.safe_load(f)
    except Exception as e:
        print('Failed to load config:', e)
        return

    connection = args.connection or cfg.get('connection')
    if not connection:
        print('Connection string required (config or --connection)'); return

    kp = args.kp if args.kp is not None else cfg.get('kp', 0.8)
    vel_max = args.vel_max if args.vel_max is not None else cfg.get('vel_max', 1.0)
    hold_time = args.hold_time if args.hold_time is not None else cfg.get('hold_time', 5.0)

    waypoints = load_waypoints_from_config(args.config, cfg.get('height', 1.5))
    if not waypoints:
        print('No waypoints found'); return

    asyncio.run(mission_run(connection, args.pose_topic, waypoints, kp, vel_max, args.tol, hold_time))


if __name__ == '__main__':
    main()
