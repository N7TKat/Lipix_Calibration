"""LI-Init launch file for Livox Mid-360s with its built-in IMU (livox_ros_driver2 CustomMsg).

Use this with a rosbag or with a livox_ros_driver2 that is already running.
To start the driver too, use livox_mid360s_driver.launch.py."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('lidar_imu_init')

    config_file = LaunchConfiguration('config_file')
    rviz = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=os.path.join(share_dir, 'config', 'mid360s.yaml'),
            description='LI-Init parameter file'),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument(
            'rviz_cfg', default_value=os.path.join(share_dir, 'rviz_cfg', 'fast_lo.rviz'),
            description='RViz2 configuration file'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (set true with `ros2 bag play --clock`)'),

        Node(
            package='lidar_imu_init',
            executable='li_init',
            name='laser_mapping',
            output='screen',
            emulate_tty=True,
            parameters=[config_file, {'use_sim_time': use_sim_time}],
            # prefix='gdb -ex run --args',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            prefix='nice',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
        ),
    ])
