"""Check production IMU defaults and actual six-axis filter message delivery."""

import math
from pathlib import Path
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from karaburan_bringup.launch_arguments import instrument_argument_declarations
from launch import LaunchContext
from launch.utilities import perform_substitutions
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def test_imu_is_opt_in_for_simulation_and_enabled_for_boat():
    context = LaunchContext()
    simulation = instrument_argument_declarations()
    boat = instrument_argument_declarations(icm20948_default='true')
    for declarations, expected in ((simulation, 'false'), (boat, 'true')):
        argument = next(item for item in declarations if item.name == 'with_icm20948')
        assert perform_substitutions(context, argument.default_value) == expected


def test_filter_publishes_orientation_without_magnetometer():
    executable = (Path(get_package_prefix('imu_filter_madgwick')) / 'lib' /
                  'imu_filter_madgwick' / 'imu_filter_madgwick_node')
    configuration = Path(__file__).parents[1] / 'config' / 'imu_filter.yaml'
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen([
            str(executable), '--ros-args', '--params-file', str(configuration),
            '-r', '__node:=imu_filter',
            '-r', 'imu/data_raw:=/test_bringup_imu/raw',
            '-r', 'imu/data:=/test_bringup_imu/filtered',
        ], stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        node = rclpy.create_node('bringup_imu_filter_test')
        received = []
        node.create_subscription(
            Imu, '/test_bringup_imu/filtered', received.append, qos_profile_sensor_data)
        publisher = node.create_publisher(Imu, '/test_bringup_imu/raw', qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 15.0
            while len(received) < 30 and time.monotonic() < deadline:
                assert process.poll() is None, 'Orientation filter exited unexpectedly'
                sample = Imu()
                sample.header.stamp = node.get_clock().now().to_msg()
                sample.header.frame_id = 'imu_link'
                sample.orientation_covariance[0] = -1.0
                sample.linear_acceleration.z = 9.80665
                publisher.publish(sample)
                rclpy.spin_once(node, timeout_sec=0.02)
                time.sleep(0.01)
            log.seek(0)
            assert len(received) >= 30, log.read()
            message = received[-1]
            quaternion = message.orientation
            assert math.sqrt(sum(value * value for value in (
                quaternion.x, quaternion.y, quaternion.z, quaternion.w))) == pytest.approx(1.0)
            assert message.orientation_covariance[0] >= 0.0
            assert message.header.frame_id == 'imu_link'
            assert message.header.stamp.sec > 0
            assert message.linear_acceleration.z == pytest.approx(9.80665)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
