#!/usr/bin/env python3
"""
slam_mission_controller.py

单进程任务控制器，通过 MAVSDK Python API 连接飞控并执行一系列航点任务。

功能说明：
- 从 YAML 配置文件或命令行参数读取航点（waypoints）和控制参数。
- 在一次与飞控的 MAVSDK 连接中执行完整任务流程：
        1) 等待遥测健康和（可选）地面站确认；
        2) 解锁/上锁（arm）并起飞到首个航点高度；
        3) 启动 Offboard 控制并按序前往每个航点；
        4) 在每个航点保持指定时间；
        5) 完成后停止 Offboard 并降落。

安全与注意事项：
- 该脚本会直接通过 MAVSDK 控制飞行器。务必在安全环境（无人员）下测试，首选仿真或去桨测试。
- 在真实飞行前确认 `--connection` 指向正确的飞控地址，`--pose-topic` 对应 SLAM 发布的位姿话题，`--lidar-yaw-deg` 与雷达相对机头的偏角一致。
- 推荐使用较保守的 `kp`、`vel_max` 和较大的 `tol` 做初始测试。

用法示例：
    python3 slam_mission_controller.py --connection udp://:14540 \
        --config /home/jetson/Desktop/drone/drone_ws/config/mission_waypoints.yaml \
        --lidar-yaw-deg 22.5 --kp 0.5 --vel-max 0.5 --tol 0.5 --hold-time 3 --wait-for-gcs

依赖：
- Python 包：`mavsdk`（pip3 install mavsdk）、`rclpy`（ROS2 环境）和 `PyYAML`。
"""

import argparse
import math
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

            # 回调：处理来自 SLAM 的位姿消息并提取位置 (x, y, z)
            # 支持的消息类型：PoseWithCovarianceStamped, PoseStamped 等。
            # 为了兼容不同消息封装，尽可能从常见字段中提取 position。
            def cb_pose(msg):
                try:
                    # 有些消息的位姿在 msg.pose.pose，有些直接在 msg.pose
                    if hasattr(msg, 'pose') and hasattr(msg.pose, 'pose'):
                        p = msg.pose.pose.position
                    elif hasattr(msg, 'pose'):
                        p = msg.pose.position
                    else:
                        p = msg.pose.position
                except Exception:
                    # 出现异常时尝试宽松提取，若失败则忽略该消息
                    p = msg.pose.position if hasattr(msg, 'pose') else None
                if p is not None:
                    # 使用线程锁保护跨线程访问（ROS spin 在独立线程）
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


async def mission_run(connection: str, pose_topic: str, waypoints: List[Tuple[float, float, float]], kp: float, vel_max: float, tol: float, hold_time: float, lidar_yaw_rad: float = 0.0, wait_for_gcs: bool = False, gcs_timeout: float = 60.0, gcs_auto_detect: bool = False, alt_diff_threshold: float = 0.5):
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

    # 读取一次飞控当前高度（相对起始点），用于起飞前记录与后续比对
    fcu_alt = None
    try:
        async for pos in drone.telemetry.position():
            fcu_alt = getattr(pos, 'relative_altitude_m', None)
            break
    except Exception:
        fcu_alt = None
    if fcu_alt is not None:
        print(f'FCU reported relative altitude: {fcu_alt} m')

    # 可选：等待地面站（GCS）连接或人工确认后再起飞
    # 目的：在实机测试中避免误起飞，允许操作员通过地面站或手动确认后才开始任务。
    if wait_for_gcs:
        print(f'等待地面站确认（自动超时 {gcs_timeout}s）...')
        if gcs_auto_detect:
            # 自动检测模式：监听飞控的 status_text，查找包含地面站关键词的提示信息
            try:
                async def _detect():
                    async for st in drone.telemetry.status_text():
                        txt = st.text.lower() if hasattr(st, 'text') else ''
                        # 通过常见关键词（例如 QGroundControl）尝试识别地面站
                        if 'qground' in txt or 'ground' in txt or 'gcs' in txt:
                            return True
                    return False

                await asyncio.wait_for(_detect(), timeout=gcs_timeout)
                print('检测到地面站状态文本，继续执行')
            except asyncio.TimeoutError:
                print('地面站自动检测超时，继续执行')
        else:
            # 手动确认模式：在终端提示用户按回车确认，超时后继续
            try:
                prompt = f"请在地面站连接后按回车继续（{gcs_timeout}s 后自动继续）: "
                await asyncio.wait_for(asyncio.get_running_loop().run_in_executor(None, input, prompt), timeout=gcs_timeout)
                print('用户确认，继续执行')
            except asyncio.TimeoutError:
                print('等待地面站超时，继续执行')

    print('Arming...')
    await drone.action.arm()

    print('Taking off to first altitude')
    # 使用第一个航点的 z 作为起飞高度（若为负值则取绝对值）
    first_z = waypoints[0][2]
    try:
        await drone.action.set_takeoff_altitude(abs(first_z))
    except Exception:
        pass
    await drone.action.takeoff()
    await asyncio.sleep(5)

    # 启动 Offboard 控制：先发送零速度命令再启动
    # Offboard 模式下持续发送速度命令来控制无人机运动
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
                # 将 SLAM（雷达）坐标系的点旋转到机体坐标系
                # 说明：用户的雷达 x 轴相对于机头顺时针偏移一个角度（例如 22.5°），
                # 因此需要将 SLAM 输出的 (x,y) 绕原点顺时针旋转该角度以对齐机体航向。
                # 传入参数 lidar_yaw_rad 为顺时针角度的弧度值。
                if lidar_yaw_rad != 0.0:
                    # 使用标准二维旋转矩阵：
                    # [x_v] = [ cosθ  sinθ][x_l]
                    # [y_v]   [-sinθ  cosθ][y_l]
                    # 其中 θ 为顺时针偏角（弧度）。
                    c = math.cos(lidar_yaw_rad)
                    s = math.sin(lidar_yaw_rad)
                    vx_map = c * cx + s * cy
                    vy_map = -s * cx + c * cy
                    cx, cy = vx_map, vy_map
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

                # 将期望速度转换为 NED（北-东-下）坐标系并发送
                # 说明：本控制器计算的 vz 为向上为正的期望垂直速度，需要在 NED 中取反发送（-vz）。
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
    # 从配置文件加载航点列表，返回格式为 [(x,y,z), ...]
    # 支持两种格式：
    # - 列表形式：[[x, y], [x, y], ...]，高度使用全局 height 或默认值
    # - 字典形式：[{"x":..., "y":..., "z":...}, ...]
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
    parser.add_argument('--lidar-yaw-deg', type=float, default=22.5, help='雷达 x 轴到机头的顺时针偏角（度），用于将 SLAM 坐标旋转到机体坐标')
    parser.add_argument('--hold-time', type=float, default=None)
    parser.add_argument('--wait-for-gcs', action='store_true', help='等待地面站连接或人工确认后再起飞')
    parser.add_argument('--gcs-timeout', type=float, default=60.0, help='等待地面站的超时时间（秒）')
    parser.add_argument('--gcs-auto-detect', action='store_true', help='尝试通过 status_text 自动检测地面站连接')
    parser.add_argument('--alt-diff-threshold', type=float, default=0.5, help='SLAM 与飞控高度差阈值（m），超限触发降落')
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

    # convert clockwise degrees to radians for rotation (clockwise sign)
    lidar_yaw_rad = math.radians(args.lidar_yaw_deg)
    asyncio.run(mission_run(connection, args.pose_topic, waypoints, kp, vel_max, args.tol, hold_time, lidar_yaw_rad, args.wait_for_gcs, args.gcs_timeout, args.gcs_auto_detect, args.alt_diff_threshold))


if __name__ == '__main__':
    main()
