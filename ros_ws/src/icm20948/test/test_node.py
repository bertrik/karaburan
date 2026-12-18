"""Verify ROS message delivery and failure handling without physical hardware."""

import time
from unittest.mock import Mock

from icm20948 import imu_node
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


@pytest.fixture
def node(monkeypatch):
    sensor = Mock()
    sensor.read.return_value = ((0.0, 0.0, 9.80665), (0.1, -0.2, 0.3))
    factory = Mock(return_value=sensor)
    monkeypatch.setattr(imu_node, 'ICM20948', factory)
    rclpy.init()
    instance = imu_node.ICM20948Node()
    factory.assert_called_once_with(1, 0x69)
    try:
        yield instance
    finally:
        instance.destroy_node()
        sensor.close.assert_called_once()
        rclpy.shutdown()


def test_publishes_stamped_imu_with_unknown_orientation(node):
    listener = rclpy.create_node('icm20948_test_listener')
    received = []
    listener.create_subscription(Imu, '/imu/data_raw', received.append, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(listener)
    try:
        deadline = time.monotonic() + 5.0
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert received
        message = received[0]
        assert message.header.frame_id == 'imu_link'
        assert message.header.stamp.sec > 0
        assert message.linear_acceleration.z == pytest.approx(9.80665)
        assert message.angular_velocity.y == pytest.approx(-0.2)
        assert message.orientation_covariance[0] == -1.0
        assert list(message.angular_velocity_covariance) == [0.0] * 9
        assert list(message.linear_acceleration_covariance) == [0.0] * 9
    finally:
        executor.shutdown()
        listener.destroy_node()


def test_failed_and_missing_samples_are_skipped_then_recover(node):
    publisher = Mock()
    node.publisher = publisher
    node.sensor.read.side_effect = [
        OSError('Disconnected'), None,
        ((1.0, 2.0, 3.0), (0.0, 0.0, 0.0)),
    ]
    node.publish_sample()
    node.publish_sample()
    publisher.publish.assert_not_called()
    node.publish_sample()
    publisher.publish.assert_called_once()
