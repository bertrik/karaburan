"""Run the physical IMU independently of the boat's actuator and navigation stack."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('i2c_address', default_value='105'),
        DeclareLaunchArgument('rate_hz', default_value='30.0'),
        DeclareLaunchArgument('frame_id', default_value='imu_link'),
        DeclareLaunchArgument('topic', default_value='/imu/data_raw'),
        Node(
            package='icm20948', executable='icm20948_node', output='screen',
            parameters=[{
                'i2c_bus': ParameterValue(LaunchConfiguration('i2c_bus'), value_type=int),
                'i2c_address': ParameterValue(LaunchConfiguration('i2c_address'), value_type=int),
                'rate_hz': ParameterValue(LaunchConfiguration('rate_hz'), value_type=float),
                'frame_id': ParameterValue(LaunchConfiguration('frame_id'), value_type=str),
                'topic': ParameterValue(LaunchConfiguration('topic'), value_type=str),
            }],
        ),
    ])
