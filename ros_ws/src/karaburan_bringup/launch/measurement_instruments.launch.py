"""Optional physical measurement instruments for Karaburan.

All instruments default to disabled so this launch file is safe on systems without
attached hardware, including the simulator and CI containers.
"""

import os

from ament_index_python.packages import get_package_share_directory
from karaburan_bringup.launch_arguments import DEFAULT_LIDAR_DEVICE
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('icm20948_enabled', default_value='false'),
        DeclareLaunchArgument('icm20948_bus', default_value='1'),
        DeclareLaunchArgument('icm20948_address', default_value='105'),
        DeclareLaunchArgument('icm20948_rate_hz', default_value='30.0'),
        DeclareLaunchArgument('temperature_enabled', default_value='false'),
        DeclareLaunchArgument('temperature_sensor_id', default_value='28.C23646D48524'),
        DeclareLaunchArgument('temperature_sensor_id_2', default_value='28.5CD456B5013C'),
        DeclareLaunchArgument('temperature_sensor_id_3', default_value='28.F95856B5013C'),
        DeclareLaunchArgument('sonar_enabled', default_value='false'),
        DeclareLaunchArgument('sonar_device', default_value='D3:01:01:02:2F:C6'),
        DeclareLaunchArgument('lidar_enabled', default_value='false'),
        DeclareLaunchArgument('lidar_device', default_value=DEFAULT_LIDAR_DEVICE),
        DeclareLaunchArgument('tof_enabled', default_value='false'),
        DeclareLaunchArgument('tof_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('bt785_enabled', default_value='false'),
        DeclareLaunchArgument('bt785_device', default_value='D3:01:01:02:2F:C6'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('karaburan_bringup'), 'launch', 'imu.launch.py')),
            condition=IfCondition(LaunchConfiguration('icm20948_enabled')),
            launch_arguments={
                'i2c_bus': LaunchConfiguration('icm20948_bus'),
                'i2c_address': LaunchConfiguration('icm20948_address'),
                'rate_hz': LaunchConfiguration('icm20948_rate_hz'),
            }.items(),
        ),
        Node(
            package='tempreader',
            executable='tempreaderNode',
            name='tempreader',
            output='screen',
            condition=IfCondition(LaunchConfiguration('temperature_enabled')),
            parameters=[{
                'sensorId': LaunchConfiguration('temperature_sensor_id'),
                'topic': '/temperature',
            }],
        ),
        Node(
            package='tempreader',
            executable='tempreaderNode',
            name='tempreader_2',
            output='screen',
            condition=IfCondition(LaunchConfiguration('temperature_enabled')),
            parameters=[{
                'sensorId': LaunchConfiguration('temperature_sensor_id_2'),
                'topic': '/temperature/sensor_2',
            }],
        ),
        Node(
            package='tempreader',
            executable='tempreaderNode',
            name='tempreader_3',
            output='screen',
            condition=IfCondition(LaunchConfiguration('temperature_enabled')),
            parameters=[{
                'sensorId': LaunchConfiguration('temperature_sensor_id_3'),
                'topic': '/temperature/sensor_3',
            }],
        ),
        Node(
            package='sonar',
            executable='sonar_node',
            name='sonar',
            output='screen',
            condition=IfCondition(LaunchConfiguration('sonar_enabled')),
            parameters=[{
                'device': LaunchConfiguration('sonar_device'),
                'topic': '/sonar',
                'frame_id': 'sonar',
            }],
        ),
        Node(
            package='lidar',
            executable='lidar_node',
            name='lidar',
            output='screen',
            condition=IfCondition(LaunchConfiguration('lidar_enabled')),
            parameters=[{
                'device': LaunchConfiguration('lidar_device'),
                'topic': '/scan',
                'frame_id': 'lidar_link',
            }],
        ),
        # ToF (Time of Flight): the VL53L0X measures distance from a laser pulse's round-trip time.
        Node(
            package='vl53l0x',
            executable='vl53l0x_node',
            name='vl53l0x',
            output='screen',
            condition=IfCondition(LaunchConfiguration('tof_enabled')),
            parameters=[{
                'topic': '/tof/distance',
                'frame_id': 'tof_link',
                'rate_hz': ParameterValue(LaunchConfiguration('tof_rate_hz'), value_type=float),
            }],
        ),
        Node(
            package='bt785',
            executable='bt785_node',
            name='bt785',
            output='screen',
            condition=IfCondition(LaunchConfiguration('bt785_enabled')),
            parameters=[{
                'device': LaunchConfiguration('bt785_device'),
                'topic': '/bt785',
                'frame_id': 'bt785',
            }],
        ),
    ])
