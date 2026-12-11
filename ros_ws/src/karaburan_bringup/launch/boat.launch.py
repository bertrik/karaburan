"""Launch the physical Karaburan boat stack."""

import os

from ament_index_python.packages import get_package_share_directory
from karaburan_bringup.launch_arguments import (
    instrument_argument_declarations,
    instrument_launch_arguments,
    recording_argument_declarations,
    recording_launch_arguments,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package_name, launch_file, launch_arguments=None):
    package_dir = get_package_share_directory(package_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(package_dir, 'launch', launch_file)),
        launch_arguments=(launch_arguments or {}).items(),
    )


def generate_launch_description():
    record_arguments = recording_launch_arguments(
        bag_prefix='karaburan', use_sim_time='false'
    )
    instrument_arguments = instrument_launch_arguments()
    declarations = recording_argument_declarations('/data/karaburan/bags')
    declarations += instrument_argument_declarations(
        lidar_default='true', icm20948_default='true')
    declarations += [
        DeclareLaunchArgument(
            'navigation_rmw', default_value='rmw_cyclonedds_cpp',
            description='ROS middleware for the physical boat processes',
        ),
        DeclareLaunchArgument(
            'navigation_composition', default_value='true',
            description='Run the Nav2 servers in one process to reduce Pi resource use',
        ),
        DeclareLaunchArgument(
            'fix_status_override_enabled',
            default_value='true',
            description=(
                'Change invalid GPS status values to STATUS_FIX while relaying '
                '/fix to /fix/valid'
            ),
        ),
        DeclareLaunchArgument(
            'motor_serial_port',
            default_value='/dev/ttyS0',
            description='Serial device connected to the motor controller',
        ),
        DeclareLaunchArgument(
            'motor_baud_rate',
            default_value='115200',
            description='Motor controller serial baud rate',
        ),
    ]

    return LaunchDescription(declarations + [
        SetEnvironmentVariable('RMW_IMPLEMENTATION', LaunchConfiguration('navigation_rmw')),
        _include('gpsd_client', 'gpsd_client-launch.py'),
        Node(
            package='navigation',
            executable='fix_status_override_node',
            name='fix_status_override_node',
            output='screen',
            parameters=[{
                'override_invalid_status': LaunchConfiguration(
                    'fix_status_override_enabled'
                ),
            }],
        ),
        _include('boatcontrol', 'boatcontrol.launch.py', {
            'serial_port': LaunchConfiguration('motor_serial_port'),
            'baud_rate': LaunchConfiguration('motor_baud_rate'),
        }),
        _include('navigation', 'nav2_stack.launch.py', {
            'use_sim_time': 'false',
            'use_composition': LaunchConfiguration('navigation_composition'),
        }),
        _include(
            'karaburan_bringup',
            'measurement_instruments.launch.py',
            instrument_arguments,
        ),
        _include('karaburan_bringup', 'storage.launch.py', record_arguments),
    ])
