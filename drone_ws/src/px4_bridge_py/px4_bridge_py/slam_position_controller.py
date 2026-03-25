#!/usr/bin/env python3
"""
slam_position_controller.py

功能：从 SLAM 发布的位姿读取当前位置（默认为 `/slam_toolbox/pose`），
并使用 MAVSDK 发送速度指令（Offboard velocity）以将无人机移到指定 SLAM 框架下的目标位置。

注意：在 Jetson 上运行此脚本需要已经安装并可用的 MAVSDK Python（pip install mavsdk），
并且飞控连接方式（例如 tcp/udp/serial）需通过 `--connection` 参数传入。

示例：
  python3 slam_position_controller.py --connection udp://:14540 --target_x 0 --target_y 0 --target_z 2

参数：
  --pose-topic      ROS2 话题，发布位姿（默认 `/slam_toolbox/pose`）
  --connection      MAVSDK 连接字符串（必填）
  --target_x/y/z    目标点（相对于 SLAM 地图坐标系）
  --kp              比例增益（默认 0.8）
  --vel-max         最大速度 m/s（默认 1.5）
  --hold-time       到达后保持秒数（默认 5）

该脚本使用 rclpy 在后台线程订阅位姿，并在 asyncio 主循环中运行 MAVSDK 控制逻辑。
"""

import argparse
import asyncio
import threading
import time
from typing import Optional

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
        self._pose = None  # (x,y,z)
        self._rclpy_ok = False
        self._node = None

    def start(self):
        def _spin():
            rclpy.init()
            node = Node('slam_pose_reader')
            self._node = node

            def cb_pose(msg):
                # support PoseStamped and PoseWithCovarianceStamped
                try:
                    if hasattr(msg, 'pose') and hasattr(msg.pose, 'pose'):
                        p = msg.pose.pose.position
                    elif hasattr(msg, 'pose'):
                        p = msg.pose.position
                    else:
                        # assume PoseStamped
                        p = msg.pose.position
                except Exception:
                    # fallback for PoseStamped
                    p = msg.pose.position if hasattr(msg, 'pose') else None
                if p is not None:
                    with self._lock:
                        self._pose = (p.x, p.y, p.z)

            # Try subscribing with both types; ROS will match if types fit
            node.create_subscription(PoseWithCovarianceStamped, self._topic, cb_pose, 10)
            node.create_subscription(PoseStamped, self._topic, cb_pose, 10)

            self._rclpy_ok = True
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

    def get_pose(self) -> Optional[tuple]:
        with self._lock:
            return self._pose


async def run_controller(connection: str, pose_reader: RosPoseReader, target: tuple, kp: float, vel_max: float, hold_time: float, alt_diff_threshold: float = 0.5):
    if System is None:
        print('MAVSDK Python not found. Please install with: pip install mavsdk')
        return

    drone = System()
    print(f'Connecting to vehicle on: {connection}')
    await drone.connect(system_address=connection)

    print('Waiting for drone...')
    async for state in drone.core.connection_state():
        if state.is_connected:
            print('Drone discovered')
            break

    print('Waiting for telemetry...')
    # simple readiness checks
    async for health in drone.telemetry.health():
        if health.is_gyrometer_calibration_ok and health.is_global_position_ok:
            break
        await asyncio.sleep(0.5)

    # 读取一次飞控当前高度（相对起始点），用于起飞前检查/记录
    fcu_alt = None
    try:
        async for pos in drone.telemetry.position():
            fcu_alt = getattr(pos, 'relative_altitude_m', None)
            break
    except Exception:
        fcu_alt = None
    if fcu_alt is not None:
        print(f'FCU reported relative altitude: {fcu_alt} m')

    print('Arming...')
    await drone.action.arm()

    print(f'Takeoff to target hover {target[2]} m')
    try:
        # 使用传入的目标高度 target[2] 作为起飞高度（直接使用，不做 max 限制）
        await drone.action.set_takeoff_altitude(float(target[2]))
    except Exception:
        pass
    await drone.action.takeoff()
    await asyncio.sleep(5)

    # Prepare offboard
    print('Starting Offboard control (velocity)')
    # send a few initial setpoints
    await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
    try:
        await drone.offboard.start()
    except Exception as e:
        print('Failed to start offboard:', e)
        print('Landing and exiting')
        await drone.action.land()
        return

    reached = False
    reached_since = None
    try:
        while True:
            current = pose_reader.get_pose()
            if current is None:
                print('No SLAM pose yet, waiting...')
                await asyncio.sleep(0.2)
                continue

            cx, cy, cz = current
            # 读取一次飞控高度并与 SLAM 高度比对，用于检测高度偏差
            try:
                async for pos in drone.telemetry.position():
                    fcu_alt = getattr(pos, 'relative_altitude_m', None)
                    break
            except Exception:
                fcu_alt = None
            if fcu_alt is not None:
                height_diff = abs(cz - fcu_alt)
                if height_diff > alt_diff_threshold:
                    print(f'高度差过大：SLAM {cz:.2f} m vs FCU {fcu_alt:.2f} m (diff {height_diff:.2f} m)，触发降落')
                    try:
                        await drone.offboard.stop()
                    except Exception:
                        pass
                    await drone.action.land()
                    return
            tx, ty, tz = target
            ex = tx - cx
            ey = ty - cy
            ez = tz - cz
            dist = (ex * ex + ey * ey + ez * ez) ** 0.5

            if dist < 0.25:
                if not reached:
                    reached = True
                    reached_since = time.time()
                    print(f'Reached target (dist {dist:.2f} m), holding...')
                else:
                    if time.time() - reached_since >= hold_time:
                        print('Hold time complete, landing')
                        break
                # send small zero velocity to hold
                vx = 0.0
                vy = 0.0
                vz = 0.0
            else:
                # simple P controller on position -> velocity
                vx = kp * ex
                vy = kp * ey
                vz = kp * ez
                # cap
                vmax = vel_max
                mag = (vx * vx + vy * vy + vz * vz) ** 0.5
                if mag > vmax:
                    s = vmax / mag
                    vx *= s
                    vy *= s
                    vz *= s

            # MAVSDK uses NED velocities: x North, y East, z Down (m/s)
            # Assuming SLAM frame aligns: x forward (North), y left? This mapping may need adjustment.
            # Here we assume slam x->north, y->east, z->up; convert to NED (z down): ned_z = -vz
            try:
                await drone.offboard.set_velocity_ned(VelocityNedYaw(vx, vy, -vz, 0.0))
            except Exception:
                pass

            await asyncio.sleep(0.2)

    finally:
        try:
            await drone.offboard.stop()
        except Exception:
            pass
        print('Landing...')
        await drone.action.land()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--pose-topic', default='/slam_toolbox/pose', help='ROS2 pose topic from SLAM')
    parser.add_argument('--connection', required=True, help='MAVSDK connection string, e.g. udp://:14540 or serial:///dev/ttyS0:921600')
    parser.add_argument('--target_x', type=float, default=0.0)
    parser.add_argument('--target_y', type=float, default=0.0)
    parser.add_argument('--target_z', type=float, default=1.5)
    parser.add_argument('--kp', type=float, default=0.8)
    parser.add_argument('--vel-max', type=float, default=1.5)
    parser.add_argument('--hold-time', type=float, default=5.0)
    parser.add_argument('--alt-diff-threshold', type=float, default=0.5, help='SLAM 与飞控高度差阈值（m），超限触发降落')

    args = parser.parse_args()

    pose_reader = RosPoseReader(args.pose_topic)
    pose_reader.start()

    target = (args.target_x, args.target_y, args.target_z)

    # run MAVSDK asyncio loop
    try:
        asyncio.run(run_controller(args.connection, pose_reader, target, args.kp, args.vel_max, args.hold_time, args.alt_diff_threshold))
    except KeyboardInterrupt:
        print('Interrupted')


if __name__ == '__main__':
    main()
