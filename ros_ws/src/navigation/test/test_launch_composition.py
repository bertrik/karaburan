"""Check that composition preserves lifecycle ownership and command routing."""

import importlib.util
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import GroupAction, OpaqueFunction
from launch_ros.actions import LifecycleNode
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest


@pytest.mark.parametrize('composed', [False, True])
@pytest.mark.parametrize('slam', [False, True])
def test_composition_selects_one_manager_and_preserves_servers(composed, slam):
    package = Path(__file__).parents[1]
    spec = importlib.util.spec_from_file_location(
        'nav2_stack_launch', package / 'launch' / 'nav2_stack.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update({
        'use_composition': str(composed).lower(),
        'slam_enabled': str(slam).lower(),
        'use_sim_time': 'false',
    })
    with patch.object(module, 'get_package_share_directory', return_value=str(package)), \
            patch.object(module, 'ComposableNodeContainer') as container, \
            patch.object(module, 'LoadComposableNodes') as load:
        launch = module.generate_launch_description()
        servers = [entity for entity in launch.entities if isinstance(entity, LifecycleNode)]
        assert len(servers) == 7
        assert all(server.condition.evaluate(context) != composed for server in servers)
        assert container.call_args.kwargs['condition'].evaluate(context) == composed
        assert container.call_args.kwargs['parameters'] == [
            str(package / 'config' / 'controller_server.yaml'),
            str(package / 'config' / 'planner_server.yaml'),
        ]
        components = container.call_args.kwargs['composable_node_descriptions']
        assert len(components) == len(servers)
        for component, server in zip(components, servers):
            assert evaluate_parameters(context, component.parameters) == evaluate_parameters(
                context, server._Node__parameters)

            def remappings(rules):
                return [tuple(context.perform_substitution(value[0]) for value in rule)
                        for rule in rules or []]
            assert remappings(component.remappings) == remappings(server._Node__remappings)

        groups = [entity for entity in launch.entities if isinstance(entity, GroupAction)]
        managers = [node for group in groups if group.condition.evaluate(context)
                    for node in group.get_sub_entities()
                    if isinstance(node, Node) and node.condition.evaluate(context)]
        assert len(managers) == (0 if composed else 1)
        loader = next(entity for entity in launch.entities if isinstance(entity, OpaqueFunction))
        assert loader.condition.evaluate(context) == composed
        if composed:
            loader.execute(context)
            component = load.call_args.kwargs['composable_node_descriptions'][0]
            assert load.call_args.kwargs['target_container'] == 'nav2_container'
            assert component.node_plugin[0].text == 'nav2_lifecycle_manager::LifecycleManager'
            parameters = evaluate_parameters(context, component.parameters)[0]
        else:
            parameters = evaluate_parameters(context, managers[0]._Node__parameters)[0]
        names = parameters['node_names']
        assert ('slam_toolbox' in names) == slam
        assert 'collision_monitor' in names
        if slam:
            assert names.index('slam_toolbox') < names.index('planner_server')
