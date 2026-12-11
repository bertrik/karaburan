"""Launch the boat's ICM-20948 and six-axis orientation filter."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('i2c_address', default_value='105'),
        DeclareLaunchArgument('rate_hz', default_value='30.0'),
        DeclareLaunchArgument('frame_id', default_value='imu_link'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('icm20948'), 'launch', 'icm20948.launch.py')),
            launch_arguments={
                'i2c_bus': LaunchConfiguration('i2c_bus'),
                'i2c_address': LaunchConfiguration('i2c_address'),
                'rate_hz': LaunchConfiguration('rate_hz'),
                'frame_id': LaunchConfiguration('frame_id'),
                'topic': '/imu/data_raw',
            }.items(),
        ),
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter',
            output='screen',
            parameters=[os.path.join(
                get_package_share_directory('karaburan_bringup'),
                'config', 'imu_filter.yaml')],
            remappings=[('imu/data_raw', '/imu/data_raw'), ('imu/data', '/imu/data')],
        ),
    ])
