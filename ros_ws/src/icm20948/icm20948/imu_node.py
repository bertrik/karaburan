"""Publish ICM-20948 accelerometer and gyroscope readings as sensor_msgs/Imu."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .driver import ICM20948


class ICM20948Node(Node):
    """Poll the physical IMU; publish only successful, fresh readings."""

    def __init__(self):
        super().__init__('icm20948')
        self.sensor = None
        defaults = {
            'i2c_bus': 1,
            'i2c_address': 0x69,
            'rate_hz': 30.0,
            'frame_id': 'imu_link',
            'topic': '/imu/data_raw',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        rate = self.get_parameter('rate_hz').value
        frame_id = self.get_parameter('frame_id').value
        if not math.isfinite(rate) or not 0 < rate <= 100:
            self.destroy_node()
            raise ValueError('rate_hz must be finite and in (0, 100]')
        if not frame_id:
            self.destroy_node()
            raise ValueError('frame_id must not be empty')
        self.frame_id = frame_id
        try:
            self.publisher = self.create_publisher(
                Imu, self.get_parameter('topic').value, qos_profile_sensor_data)
            self.sensor = ICM20948(
                self.get_parameter('i2c_bus').value,
                self.get_parameter('i2c_address').value,
            )
            self.timer = self.create_timer(1.0 / rate, self.publish_sample)
        except Exception:
            self.destroy_node()
            raise
        self.get_logger().info(
            'ICM-20948 ready; publishing acceleration and angular velocity')

    def publish_sample(self):
        """Skip failed transactions and data that has not been refreshed."""
        try:
            sample = self.sensor.read()
        except OSError as error:
            self.get_logger().error(
                f'ICM-20948 I2C read failed: {error}', throttle_duration_sec=5.0)
            return
        if sample is None:
            return
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        # No orientation estimate; zero covariance means unknown measurement variance.
        message.orientation.w = 1.0
        message.orientation_covariance[0] = -1.0
        acceleration, angular_velocity = sample
        (message.linear_acceleration.x, message.linear_acceleration.y,
         message.linear_acceleration.z) = acceleration
        (message.angular_velocity.x, message.angular_velocity.y,
         message.angular_velocity.z) = angular_velocity
        self.publisher.publish(message)

    def destroy_node(self):
        """Close the bus on shutdown and on partially completed startup."""
        if self.sensor is not None:
            self.sensor.close()
            self.sensor = None
        return super().destroy_node()


def main(args=None):
    """Run the node until shutdown; report startup failures with a nonzero exit."""
    rclpy.init(args=args)
    node = None
    try:
        node = ICM20948Node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
