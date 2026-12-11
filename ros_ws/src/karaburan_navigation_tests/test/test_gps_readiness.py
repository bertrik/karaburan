"""Reject DDS-only readiness while keeping startup inside the original deadline."""

import importlib
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


def runner_node(module, state_future):
    node = SimpleNamespace(
        samples=[{}], invalid=False,
        client=SimpleNamespace(server_is_ready=lambda: True),
        from_ll=SimpleNamespace(service_is_ready=lambda: True),
        navigation_state=SimpleNamespace(service_is_ready=lambda: True,
                                         call_async=Mock(side_effect=state_future)))
    node.spin_until = lambda predicate, deadline: module.GpsRunner.spin_until(
        node, predicate, deadline)
    return node


def test_discovered_action_must_wait_through_inactive_and_activating_states(monkeypatch):
    module = importlib.import_module('karaburan_navigation_tests.gps_runner')
    states = [module.State.PRIMARY_STATE_INACTIVE,
              module.State.TRANSITION_STATE_ACTIVATING, module.State.PRIMARY_STATE_ACTIVE]
    seen = []

    def state_future(_request):
        state = states[len(seen)]
        seen.append(state)
        return SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(
            current_state=SimpleNamespace(id=state)))

    node = runner_node(module, state_future)
    spin = Mock()
    monkeypatch.setattr(module.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(module.rclpy, 'spin_once', spin)
    module.GpsRunner.wait_for_navigation(node, module.time.monotonic() + 1)
    assert seen == states
    assert node.navigation_state.call_async.call_count == 3
    assert spin.call_count == 2


def test_lifecycle_service_wait_uses_the_same_wall_deadline(monkeypatch):
    module = importlib.import_module('karaburan_navigation_tests.gps_runner')
    node = runner_node(module, lambda _request: SimpleNamespace(done=lambda: False))
    monkeypatch.setattr(module.rclpy, 'ok', lambda: True)
    spin = Mock()
    monkeypatch.setattr(module.rclpy, 'spin_once', spin)
    monkeypatch.setattr(module.time, 'monotonic', Mock(side_effect=[0, 2]))
    with pytest.raises(TimeoutError, match='wall-clock deadline'):
        module.GpsRunner.wait_for_navigation(node, 1)
    assert node.navigation_state.call_async.call_count == 1
    spin.assert_not_called()


def test_immediate_inactive_responses_cannot_extend_the_deadline(monkeypatch):
    module = importlib.import_module('karaburan_navigation_tests.gps_runner')
    node = runner_node(module, lambda _request: SimpleNamespace(
        done=lambda: True, result=lambda: SimpleNamespace(
            current_state=SimpleNamespace(id=module.State.PRIMARY_STATE_INACTIVE))))
    monkeypatch.setattr(module.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(module.time, 'monotonic', Mock(side_effect=[0, 2]))
    spin = Mock()
    monkeypatch.setattr(module.rclpy, 'spin_once', spin)
    with pytest.raises(TimeoutError, match='wall-clock deadline'):
        module.GpsRunner.wait_for_navigation(node, 1)
    assert node.navigation_state.call_async.call_count == 1
    assert spin.call_count == 1
