# ROS2 Autonomous Drone Workspace

这是为 PX4 + 宇树 L2（unilidar）构建的 ROS2 (Humble) 项目工作区模板。

快速开始：

- 将驱动包移动或软链接到 `drone_ws/src/`（当前工作区下存在 `unilidar_sdk2-main`，建议将其放入 `drone_ws/src/`）
- 在 Jetson 上安装 ROS2 Humble、colcon、mavsdk（或 mavros/mavros_msgs）以及 `slam_toolbox`。
- 构建：

```bash
cd /home/jetson/Desktop/drone/drone_ws
colcon build --symlink-install
```

启动示例见 `launch/` 目录。
