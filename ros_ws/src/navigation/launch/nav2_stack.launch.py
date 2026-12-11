import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LifecycleNode, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    boat_xacro = PathJoinSubstitution([
        FindPackageShare('navigation'),
        'config',
        'karaburan.xacro'
    ])
    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        boat_xacro
    ])
    controller_yaml = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'controller_server.yaml'
    )
    collision_monitor_yaml = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'collision_monitor.yaml'
    )
    reverse_arc_yaml = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'reverse_arc_controller.yaml'
    )
    planner_server_yaml = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'planner_server.yaml'
    )
    behavior_yaml = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'behavior_server.yaml'
    )
    ekf_yaml = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'ekf.yaml'
    )
    navsat_yaml = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'navsat.yaml'
    )
    bt_navigator_yaml = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'bt_navigator.yaml'
    )
    navigate_to_pose_bt = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'navigate_to_pose_boat.xml'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_enabled = LaunchConfiguration('slam_enabled')
    use_composition = LaunchConfiguration('use_composition')
    slam_file = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'slam_params.yaml'
    )

    components = []
    managers = []

    def server(*, package, plugin, executable, **kwargs):
        """Use identical parameters and command routing in both execution modes."""
        components.append(ComposableNode(
            package=package, plugin=plugin, name=kwargs['name'],
            namespace=kwargs.get('namespace', ''),
            parameters=kwargs.get('parameters', []),
            remappings=kwargs.get('remappings', []),
        ))
        return LifecycleNode(
            package=package, executable=executable,
            condition=UnlessCondition(use_composition), **kwargs)

    def manager(**kwargs):
        """Keep the lifecycle order and failure detection unchanged in composition."""
        managers.append((kwargs['parameters'], kwargs['condition']))
        return GroupAction(
            condition=UnlessCondition(use_composition), actions=[Node(**kwargs)])

    def load_manager(context):
        parameters = [values for values, condition in managers if condition.evaluate(context)]
        assert len(parameters) == 1
        return [LoadComposableNodes(
            target_container='nav2_container',
            composable_node_descriptions=[ComposableNode(
                package='nav2_lifecycle_manager',
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_navigation',
                parameters=parameters[0] + [{'use_sim_time': use_sim_time}],
            )],
        )]

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='karaburan_robot_state_publisher',
            parameters=[{'robot_description': robot_description,
                         'publish_frequency': 1.0,
                         'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_map_to_odom',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'map',
                '--child-frame-id', 'odom'
            ],
            parameters=[
                {'use_sim_time': use_sim_time}
            ],
            condition=UnlessCondition(slam_enabled),
            output='screen'
        ),
        server(
            package='nav2_bt_navigator',
            plugin='nav2_bt_navigator::BtNavigator',
            executable='bt_navigator',
            name='bt_navigator',
            namespace='',
            parameters=[bt_navigator_yaml, {
                'use_sim_time': use_sim_time,
                'default_nav_to_pose_bt_xml': navigate_to_pose_bt,
            }],
            output='screen'
        ),
        server(
            package='nav2_controller',
            plugin='nav2_controller::ControllerServer',
            executable='controller_server',
            name='controller_server',
            namespace='',
            parameters=[
                controller_yaml, {'use_sim_time': use_sim_time}
            ],
            remappings=[('/cmd_vel', '/cmd_vel_planner')],
            output='log'
        ),
        server(
            package='nav2_collision_monitor',
            plugin='nav2_collision_monitor::CollisionMonitor',
            executable='collision_monitor',
            name='collision_monitor',
            namespace='',
            parameters=[
                collision_monitor_yaml, {'use_sim_time': use_sim_time}
            ],
            output='screen',
        ),
        Node(
            package='navigation',
            executable='reverse_arc_controller',
            name='reverse_arc_controller',
            parameters=[reverse_arc_yaml, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
        server(
            package='nav2_planner',
            plugin='nav2_planner::PlannerServer',
            executable='planner_server',
            name='planner_server',
            namespace='',
            parameters=[
                planner_server_yaml, {'use_sim_time': use_sim_time}
            ],
            output='log'
        ),
        server(
            package='nav2_behaviors',
            plugin='behavior_server::BehaviorServer',
            executable='behavior_server',
            name='behavior_server',
            namespace='',
            output='screen',
            parameters=[behavior_yaml, {'use_sim_time': use_sim_time}],
            remappings=[('/cmd_vel', '/cmd_vel_planner')],
        ),
        server(
            package='nav2_waypoint_follower',
            plugin='nav2_waypoint_follower::WaypointFollower',
            executable='waypoint_follower',
            name='waypoint_follower',
            namespace='',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        server(
            package='nav2_smoother',
            plugin='nav2_smoother::SmootherServer',
            executable='smoother_server',
            name='smoother_server',
            namespace='',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'smoother_plugins': ['simple_smoother'],
                'simple_smoother': {
                    'plugin': 'nav2_smoother::SimpleSmoother',
                    'tolerance': 0.1
                }
            }]
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            namespace='',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '--ros-args',
                '--params-file', ekf_yaml,
            ],
        ),
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            parameters=[navsat_yaml, {'use_sim_time': use_sim_time}],
            remappings=[
                ('/gps/fix', '/fix/valid'),
                ('/imu', '/imu/data')
            ]
        ),
        manager(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': [
                    'controller_server',
                    'collision_monitor',
                    'behavior_server',
                    'smoother_server',
                    'bt_navigator',
                    'waypoint_follower',
                    'slam_toolbox',
                    'planner_server',
                ]
            }],
            condition=IfCondition(slam_enabled),
        ),
        manager(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': [
                    'controller_server',
                    'collision_monitor',
                    'planner_server',
                    'behavior_server',
                    'smoother_server',
                    'bt_navigator',
                    'waypoint_follower',
                ]
            }],
            condition=UnlessCondition(slam_enabled),
        ),
    ]

    launch_actions = [
        DeclareLaunchArgument(
            'use_composition', default_value='false',
            description='Share a Nav2 component container to reduce CPU and memory overhead',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use /clock (true) or the system clock (false)',
        ),
        DeclareLaunchArgument(
            'slam_enabled',
            default_value='true',
            description='Run SLAM Toolbox and let it publish map to odom',
        ),
        LogInfo(msg=['slam_params_file = ', slam_file]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('slam_toolbox'),
                    'launch',
                    'online_async_launch.py',
                ])
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': slam_file,
                'use_lifecycle_manager': 'true',
            }.items(),
            condition=IfCondition(slam_enabled),
        ),
    ]
    return LaunchDescription(launch_actions + nodes + [
        ComposableNodeContainer(
            condition=IfCondition(use_composition),
            name='nav2_container', namespace='',
            package='rclcpp_components', executable='component_container_isolated',
            # Keep sensor and localization callbacks ahead of heavy Nav2 work.
            # Increasing niceness is unprivileged; bond timeouts stay unchanged.
            prefix='nice -n 5',
            # Costmaps are child nodes: LoadComposableNodes only forwards the
            # server's parameters, so they also need the process-wide YAML.
            parameters=[controller_yaml, planner_server_yaml],
            composable_node_descriptions=components, output='screen',
        ),
        OpaqueFunction(function=load_manager, condition=IfCondition(use_composition)),
    ])
