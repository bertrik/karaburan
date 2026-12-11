"""Launch one bounded GPS scenario in its original geographic world."""

import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from karaburan_navigation_tests.gps_geometry import scenario
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_scenario(context):
    """Use the real route coordinates and spawn beside its first waypoint."""
    share = Path(get_package_share_directory('karaburan_simulation'))
    config = json.loads((share / 'config' / 'ravensberg_mvp.json').read_text())
    route = scenario(LaunchConfiguration('scenario').perform(context), config)
    world = share / ('generated/ravensberg_mvp.sdf' if route['ravensberg']
                     else 'worlds/world.sdf')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'sim.launch.py')),
        launch_arguments={
            'world_sdf': str(world),
            'world_name': 'ravensberg' if route['ravensberg'] else 'ocean',
            'x': str(route['start'][0]), 'y': str(route['start'][1]),
            'Y': str(route['start'][2]),
            'headless': 'true', 'with_rviz': 'false', 'with_map': 'false',
            'record_enabled': 'false',
        }.items(),
    )]


def generate_launch_description():
    """Build the isolated GPS launch description."""
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='gps_smoke'),
        OpaqueFunction(function=launch_scenario),
    ])
