from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


ORIGIN_LATITUDE = 52.018599
ORIGIN_LONGITUDE = 4.708720


def generate_launch_description():
    open_browser = LaunchConfiguration('open_browser')
    port = LaunchConfiguration('port')
    origin_latitude = LaunchConfiguration('origin_latitude')
    origin_longitude = LaunchConfiguration('origin_longitude')
    url = ['http://127.0.0.1:', port]
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the simulation clock'
        ),
        DeclareLaunchArgument(
            'open_browser', default_value='true',
            description='Open the Leaflet map in the default browser'
        ),
        DeclareLaunchArgument('port', default_value='8088'),
        DeclareLaunchArgument('origin_latitude', default_value=str(ORIGIN_LATITUDE)),
        DeclareLaunchArgument('origin_longitude', default_value=str(ORIGIN_LONGITUDE)),
        Node(
            package='karaburan_ui',
            executable='leaflet_map',
            name='leaflet_map',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'port': ParameterValue(port, value_type=int),
                'origin_latitude': ParameterValue(origin_latitude, value_type=float),
                'origin_longitude': ParameterValue(origin_longitude, value_type=float),
            }],
            output='screen',
        ),
        TimerAction(
            period=2.0,
            actions=[ExecuteProcess(
                cmd=['python3', '-m', 'webbrowser', '-t', url],
                output='screen',
            )],
            condition=IfCondition(open_browser),
        ),
    ])
