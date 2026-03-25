from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    ld = LaunchDescription()

    # 启动SITL仿真环境，提示用户单独启动PX4 SITL
    ld.add_action(ExecuteProcess(cmd=['bash', '-lc', 'echo "Start your PX4 SITL separately (e.g., make px4_sitl_default)"'], shell=False))

    # 启动slam_toolbox节点，进行SLAM建图
    ld.add_action(Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox'))

    return ld
