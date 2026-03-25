from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    ld = LaunchDescription()

    # 启动px4_bridge节点，连接PX4飞控
    ld.add_action(Node(package='px4_bridge', executable='px4_bridge_node', name='px4_bridge'))

    # 启动hold_position节点，保持无人机位置稳定
    ld.add_action(Node(package='flight_control', executable='hold_position_node', name='hold_position'))

    return ld
