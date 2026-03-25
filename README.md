# Autonomous Drone (ROS2 + PX4 + UniLidar L2)

简要说明：本仓库在 Jetson 上集成 PX4（MAVSDK 控制）与 宇树 UniLidar L2 驱动（ROS2），用于基于激光雷达的 SLAM 与定点/航点飞行测试。

主要目录与文件：
- `drone_ws/` — ROS2 工作区（colcon 构建）
- `drone_ws/config/mission_waypoints.yaml` — SLAM 航点任务配置（xy 列表、默认高度、速度等）
- `drone_ws/config/mission.yaml` — 简单起飞悬停任务配置（用于 `px4_mission.py`）
- `drone_ws/src/px4_bridge_py/px4_bridge_py/slam_position_controller.py` — 每点起飞-到位-降落的控制器
- `drone_ws/src/px4_bridge_py/px4_bridge_py/slam_mission_controller.py` — 单进程连续巡航控制器（一次起飞、遍历航点、最后降落）
- `drone_ws/src/px4_bridge_py/px4_bridge_py/run_slam_mission.py` — YAML 驱动的逐点运行器（每点独立起降，测试用）
- `drone_ws/src/px4_bridge_py/px4_bridge_py/run_slam_mission.sh` — 简单的 bash wrapper，自动 source 环境并运行 Python 运行器
- `drone_ws/src/px4_bridge_py/px4_bridge_py/px4_mission.py` — 简单的 MAVSDK 起飞-悬停-降落示例（已切换到读取 `config/mission.yaml`）
- `unilidar_sdk2-main/unitree_lidar_ros2` — 本地 UniLidar ROS2 驱动（net/serial 模式）

快速依赖安装（Jetson）：
```bash
# 系统依赖
sudo apt update && sudo apt install -y python3-pip git python3-venv

# ROS2 Humble 请按官方安装说明安装（确保已 source /opt/ros/humble/setup.bash）

# Python 依赖（在全局或虚拟环境）
pip3 install mavsdk pyyaml
```

构建 ROS2 工作区：
```bash
cd ~/Desktop/drone/drone_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select unitree_lidar_ros2 px4_bridge_py || true
source install/setup.bash
```

运行 UniLidar（网口示例）：
```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/drone/drone_ws/install/setup.bash
ros2 launch unitree_lidar_ros2 launch.py work_mode:=0 lidar_ip:=192.168.1.62 local_ip:=192.168.1.2 local_port:=6201 lidar_port:=6101 cloud_topic:=/unilidar/cloud
```

查看点云（本机或 Jetson）：
- 使用 `ros2 topic list` / `ros2 topic info /unilidar/cloud` 确认发布。
- 在 RViz 中把 `PointCloud2` 的 Topic 设为 `/unilidar/cloud`，Fixed Frame 设为 `unilidar_lidar`（或监听脚本输出的 frame）。

运行巡航任务（单次起飞、逐点飞行、最后降落）：
```bash
# 使用 config 中的 connection（或用 --connection 覆盖）
python3 ~/Desktop/drone/drone_ws/src/px4_bridge_py/px4_bridge_py/slam_mission_controller.py --config ~/Desktop/drone/drone_ws/config/mission_waypoints.yaml
```

测试注意事项（安全第一）：
- 运行任何控制脚本前请移除桨叶或在安全试验环境进行。
- 确认 MAVSDK 的连接字符串 `--connection` 对应你的飞控连接（SITL、UDP、串口等）。
- SLAM 与飞控坐标系可能不完全一致，首次测试时保持低速与低高度并观察行为。

开发与调试提示：
- 若点云为空，先用 `tcpdump`/`ss` 检查 UDP 数据包是否到达；确认 `unitree_lidar_ros2` 日志中 UDP bind/recv 信息。
- 若需要把多点任务改为在单次 MAVSDK 连接中完成，使用 `slam_mission_controller.py`（已实现）。

如需我帮你：
- 运行一次任务并收集日志；
- 添加更详细的 README 或示例 launch；
- 将仓库整理为可发布的 release。

------
项目已推送到你的 GitHub 仓库（若已授权并添加公钥）。

作者：自动化助理（在 Jetson 上协助构建与测试）
# drone_ws