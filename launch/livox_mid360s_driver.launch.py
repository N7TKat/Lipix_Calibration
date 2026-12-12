"""Live LI-Init calibration of a Livox Mid-360s: livox_ros_driver2 + LI-Init + RViz2.

The driver is started in CustomMsg mode (xfer_format = 1), which LI-Init's Livox path
(lidar_type: 1) requires. Set the LiDAR / host IP addresses in the driver's JSON file
(livox_ros_driver2/config/MID360s_config.json) or pass your own with driver_config:=...

Example:
  ros2 launch lidar_imu_init livox_mid360s_driver.launch.py
  ros2 launch lidar_imu_init livox_mid360s_driver.launch.py driver_config:=/path/to/MID360s_config.json
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('lidar_imu_init')
    livox_share_dir = get_package_share_directory('livox_ros_driver2')

    config_file = LaunchConfiguration('config_file')
    driver_config = LaunchConfiguration('driver_config')
    frame_id = LaunchConfiguration('frame_id')
    rviz = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')

    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[{
            'xfer_format': 1,          # 1 = livox_ros_driver2/msg/CustomMsg (required by lidar_type: 1)
            'multi_topic': 0,          # all LiDARs on /livox/lidar and /livox/imu
            'data_src': 0,             # 0 = live LiDAR
            'publish_freq': 10.0,      # Hz; must match initialization.orig_odom_freq in the LI-Init config
            'output_data_type': 0,
            'frame_id': frame_id,
            'lvx_file_path': '',
            'user_config_path': driver_config,
            'cmdline_input_bd_code': 'livox0000000001',
        }],
    )

    li_init = Node(
        package='lidar_imu_init',
        executable='li_init',
        name='laser_mapping',
        output='screen',
        emulate_tty=True,
        parameters=[config_file],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        prefix='nice',
        arguments=['-d', rviz_cfg],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=os.path.join(share_dir, 'config', 'mid360s.yaml'),
            description='LI-Init parameter file'),
        DeclareLaunchArgument(
            'driver_config',
            default_value=os.path.join(livox_share_dir, 'config', 'MID360s_config.json'),
            description='livox_ros_driver2 JSON config (LiDAR and host IP addresses)'),
        DeclareLaunchArgument(
            'frame_id', default_value='livox_frame', description='frame_id of the driver output'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument(
            'rviz_cfg', default_value=os.path.join(share_dir, 'rviz_cfg', 'fast_lo.rviz'),
            description='RViz2 configuration file'),
        livox_driver,
        li_init,
        rviz_node,
    ])
