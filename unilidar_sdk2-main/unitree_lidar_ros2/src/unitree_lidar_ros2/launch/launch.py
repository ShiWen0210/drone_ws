import os
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Declare launch arguments so users can override from command line
    decl_work_mode = DeclareLaunchArgument('work_mode', default_value='1', description='0=network,1=serial (driver-specific)')
    decl_initialize_type = DeclareLaunchArgument('initialize_type', default_value='2')
    decl_serial_port = DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0')
    decl_baudrate = DeclareLaunchArgument('baudrate', default_value='4000000')
    decl_lidar_ip = DeclareLaunchArgument('lidar_ip', default_value='192.168.1.62')
    decl_local_ip = DeclareLaunchArgument('local_ip', default_value='192.168.1.2')
    decl_local_port = DeclareLaunchArgument('local_port', default_value='6201')
    decl_lidar_port = DeclareLaunchArgument('lidar_port', default_value='6101')
    decl_cloud_topic = DeclareLaunchArgument('cloud_topic', default_value='unilidar/cloud')
    decl_cloud_frame = DeclareLaunchArgument('cloud_frame', default_value='unilidar_lidar')
    decl_imu_topic = DeclareLaunchArgument('imu_topic', default_value='unilidar/imu')
    decl_imu_frame = DeclareLaunchArgument('imu_frame', default_value='unilidar_imu')

    # LaunchConfigurations
    work_mode = LaunchConfiguration('work_mode')
    initialize_type = LaunchConfiguration('initialize_type')
    serial_port = LaunchConfiguration('serial_port')
    baudrate = LaunchConfiguration('baudrate')
    lidar_ip = LaunchConfiguration('lidar_ip')
    local_ip = LaunchConfiguration('local_ip')
    local_port = LaunchConfiguration('local_port')
    lidar_port = LaunchConfiguration('lidar_port')
    cloud_topic = LaunchConfiguration('cloud_topic')
    cloud_frame = LaunchConfiguration('cloud_frame')
    imu_topic = LaunchConfiguration('imu_topic')
    imu_frame = LaunchConfiguration('imu_frame')
    # Run unitree lidar
    node1 = Node(
        package='unitree_lidar_ros2',
        executable='unitree_lidar_ros2_node',
        name='unitree_lidar_ros2_node',
        output='screen',
        parameters=[
            {'initialize_type': initialize_type},
            {'work_mode': work_mode},
            {'use_system_timestamp': True},
            {'range_min': 0.0},
            {'range_max': 100.0},
            {'cloud_scan_num': 18},

            {'serial_port': serial_port},
            {'baudrate': baudrate},

            {'lidar_port': lidar_port},
            {'lidar_ip': lidar_ip},
            {'local_port': local_port},
            {'local_ip': local_ip},

            {'cloud_frame': cloud_frame},
            {'cloud_topic': cloud_topic},
            {'imu_frame': imu_frame},
            {'imu_topic': imu_topic},
        ],
    )

    # Optionally run Rviz if an X display is available
    package_path = subprocess.check_output(['ros2', 'pkg', 'prefix', 'unitree_lidar_ros2']).decode('utf-8').rstrip()
    rviz_config_file = os.path.join(package_path, 'share', 'unitree_lidar_ros2', 'view.rviz')
    print("rviz_config_file = " + rviz_config_file)

    launch_items = [
        decl_work_mode,
        decl_initialize_type,
        decl_serial_port,
        decl_baudrate,
        decl_lidar_ip,
        decl_local_ip,
        decl_local_port,
        decl_lidar_port,
        decl_cloud_topic,
        decl_cloud_frame,
        decl_imu_topic,
        decl_imu_frame,
        node1,
    ]

    if os.environ.get('DISPLAY'):
        rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            output='log'
        )
        launch_items.append(rviz_node)
    else:
        print('No DISPLAY found, skipping rviz2 (run rviz2 manually if you have a GUI).')

    return LaunchDescription(launch_items)
