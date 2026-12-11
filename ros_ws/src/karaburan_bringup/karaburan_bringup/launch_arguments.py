"""Shared launch arguments for optional instruments and MCAP recording."""

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


DEFAULT_LIDAR_DEVICE = (
    '/dev/serial/by-id/'
    'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
)


def recording_argument_declarations(output_dir):
    """Declare the recording arguments exposed by a top-level launch file."""
    return [
        DeclareLaunchArgument('record_enabled', default_value='false'),
        DeclareLaunchArgument('record_profile', default_value='navigation'),
        DeclareLaunchArgument('record_include_scan', default_value='false'),
        DeclareLaunchArgument('record_extra_topics', default_value=''),
        DeclareLaunchArgument('record_output_dir', default_value=output_dir),
        DeclareLaunchArgument('record_max_bag_duration', default_value='900'),
        DeclareLaunchArgument('record_max_bag_size', default_value='2147483648'),
        DeclareLaunchArgument('record_start_delay', default_value='5.0'),
    ]


def recording_launch_arguments(*, bag_prefix, use_sim_time):
    """Map top-level recording arguments to storage.launch.py arguments."""
    return {
        'enabled': LaunchConfiguration('record_enabled'),
        'profile': LaunchConfiguration('record_profile'),
        'include_scan': LaunchConfiguration('record_include_scan'),
        'extra_topics': LaunchConfiguration('record_extra_topics'),
        'output_dir': LaunchConfiguration('record_output_dir'),
        'bag_prefix': bag_prefix,
        'max_bag_duration': LaunchConfiguration('record_max_bag_duration'),
        'max_bag_size': LaunchConfiguration('record_max_bag_size'),
        'start_delay': LaunchConfiguration('record_start_delay'),
        'use_sim_time': use_sim_time,
    }


def instrument_argument_declarations(*, lidar_default='false', icm20948_default='false'):
    """Declare optional physical-instrument arguments."""
    return [
        DeclareLaunchArgument('with_icm20948', default_value=icm20948_default),
        DeclareLaunchArgument('icm20948_bus', default_value='1'),
        DeclareLaunchArgument('icm20948_address', default_value='105'),
        DeclareLaunchArgument('icm20948_rate_hz', default_value='30.0'),
        DeclareLaunchArgument('with_temperature', default_value='false'),
        DeclareLaunchArgument('temperature_sensor_id', default_value='28.C23646D48524'),
        DeclareLaunchArgument('temperature_sensor_id_2', default_value='28.5CD456B5013C'),
        DeclareLaunchArgument('temperature_sensor_id_3', default_value='28.F95856B5013C'),
        DeclareLaunchArgument('with_sonar', default_value='false'),
        DeclareLaunchArgument('sonar_device', default_value='D3:01:01:02:2F:C6'),
        DeclareLaunchArgument('with_lidar', default_value=lidar_default),
        DeclareLaunchArgument('lidar_device', default_value=DEFAULT_LIDAR_DEVICE),
        DeclareLaunchArgument('with_tof', default_value='false'),
        DeclareLaunchArgument('tof_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('with_bt785', default_value='false'),
        DeclareLaunchArgument('bt785_device', default_value='D3:01:01:02:2F:C6'),
    ]


def instrument_launch_arguments():
    """Map top-level instrument arguments to measurement_instruments.launch.py."""
    return {
        'icm20948_enabled': LaunchConfiguration('with_icm20948'),
        'icm20948_bus': LaunchConfiguration('icm20948_bus'),
        'icm20948_address': LaunchConfiguration('icm20948_address'),
        'icm20948_rate_hz': LaunchConfiguration('icm20948_rate_hz'),
        'temperature_enabled': LaunchConfiguration('with_temperature'),
        'temperature_sensor_id': LaunchConfiguration('temperature_sensor_id'),
        'temperature_sensor_id_2': LaunchConfiguration('temperature_sensor_id_2'),
        'temperature_sensor_id_3': LaunchConfiguration('temperature_sensor_id_3'),
        'sonar_enabled': LaunchConfiguration('with_sonar'),
        'sonar_device': LaunchConfiguration('sonar_device'),
        'lidar_enabled': LaunchConfiguration('with_lidar'),
        'lidar_device': LaunchConfiguration('lidar_device'),
        'tof_enabled': LaunchConfiguration('with_tof'),
        'tof_rate_hz': LaunchConfiguration('tof_rate_hz'),
        'bt785_enabled': LaunchConfiguration('with_bt785'),
        'bt785_device': LaunchConfiguration('bt785_device'),
    }
