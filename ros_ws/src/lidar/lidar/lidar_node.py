#!/usr/bin/env python3
# Copyright 2025 Bertrik Sikken <bertrik@sikken.nl>
from collections import deque
import math
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial


class FrameExtractor:

    FRAME_SIZE = 60

    STATE_HEADER_1 = 1
    STATE_HEADER_2 = 2
    STATE_COLLECT = 3

    def __init__(self) -> None:
        self.state = self.STATE_HEADER_1
        self.index = 0
        self.data = bytearray(FrameExtractor.FRAME_SIZE)

    def process(self, b) -> bytes | None:
        """Process one byte and return a complete frame when available."""
        # store byte if it fits
        if self.index < FrameExtractor.FRAME_SIZE:
            self.data[self.index] = b
            self.index += 1

        # update state
        if self.state == self.STATE_HEADER_1:
            if b != 0x55:
                self.index = 0
            else:
                self.state = self.STATE_HEADER_2
        elif self.state == self.STATE_HEADER_2:
            if b != 0xAA:
                self.index = 0
                self.state = self.STATE_HEADER_1
                return self.process(b)
            else:
                self.state = self.STATE_COLLECT
        elif self.state == self.STATE_COLLECT:
            if self.index == FrameExtractor.FRAME_SIZE:
                self.index = 0
                self.state = self.STATE_HEADER_1
                return bytes(self.data)

        return None


class MysteryLidar:

    RAYS_PER_ROTATION = 576  # 16 rays per 10 degree packet

    def __init__(self, device):
        self.serial = serial.Serial(device, baudrate=230400, timeout=None)
        self.extractor = FrameExtractor()
        # Keep at most one rotation: older packets are superseded by newer angles.
        self.frames = deque(maxlen=self.RAYS_PER_ROTATION // 16)

    def open(self) -> None:  # noqa: A003 - mirrors the serial-port API
        if not self.serial.is_open:
            self.serial.open()

    def poll(self) -> bytes | None:
        num = self.serial.in_waiting
        if num == 0 and not self.frames:
            # Accumulate approximately one packet without 1000 idle wakeups/s.
            time.sleep(0.005)
        elif num:
            data = self.serial.read(num)
            for b in data:
                result = self.extractor.process(b)
                if result:
                    self.frames.append(result)
        return self.frames.popleft() if self.frames else None

    def close(self) -> None:
        self.serial.close()


class LidarNode(Node):

    def __init__(self):
        super().__init__('lidar')
        self.declare_parameter('device', value=(
            '/dev/serial/by-id/'
            'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
        ))
        self.declare_parameter('topic', value='/scan')
        self.declare_parameter('frame_id', value='laser')

        device = self.get_parameter('device').get_parameter_value().string_value
        self.lidar = MysteryLidar(device)

        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value

        topic = self.get_parameter('topic').get_parameter_value().string_value
        self.publisher = self.create_publisher(LaserScan, topic, 10)

        # initialise LaserScan message
        self.msg = LaserScan()
        self.msg.header.frame_id = self.frame_id
        self.msg.range_min = 0.02  # radius of scanner head is 2 cm
        self.msg.range_max = 10.0  # assumed
        # Time between full 360-degree sweeps: approximately 6 rotations/second.
        self.msg.scan_time = 1.0 / 5.8
        self.msg.intensities = [0.0] * MysteryLidar.RAYS_PER_ROTATION
        self.msg.ranges = [0.0] * MysteryLidar.RAYS_PER_ROTATION
        self.msg.time_increment = (
            self.msg.scan_time / MysteryLidar.RAYS_PER_ROTATION
        )  # time between rays
        self.msg.angle_min = math.radians(0.0)
        self.msg.angle_max = math.radians(360.0)
        self.msg.angle_increment = math.radians(360.0 / MysteryLidar.RAYS_PER_ROTATION)

        # create and start listen thread
        self.thread = threading.Thread(target=self.node_task, daemon=True)
        self.thread.start()

    def node_task(self) -> None:
        self.lidar.open()
        while rclpy.ok():
            frame = self.lidar.poll()
            if frame:
                self.process_frame(frame)
        self.lidar.close()

    def process_frame(self, frame: bytes) -> None:
        if len(frame) != FrameExtractor.FRAME_SIZE:
            return
        fsa = (frame[6] + (frame[7] << 8)) / 64.0 - 640
        lsa = (frame[56] + (frame[57] << 8)) / 64.0 - 640
        # A serial framing error can decode to a negative index beyond the
        # range array. Discard this packet instead of killing the reader thread.
        if not (0.0 <= fsa < 360.0 and 0.0 <= lsa <= 360.0):
            return
        now = self.get_clock().now()
        if lsa < fsa:
            lsa += 360.0
        step = (lsa - fsa) / 16

        idx = 8
        angle = fsa
        for i in range(16):
            dist = (frame[idx] + (frame[idx + 1] << 8)) & 0x3FFF
            intensity = frame[idx + 2]
            idx += 3

            ray = int(angle * MysteryLidar.RAYS_PER_ROTATION / 360)
            if 0 <= ray < MysteryLidar.RAYS_PER_ROTATION:
                self.msg.ranges[-ray] = dist / 1000.0
                self.msg.intensities[-ray] = float(intensity)

            angle += step
            if angle >= 360.0:
                angle -= 360.0

                # publish current message
                self.msg.header.stamp = now.to_msg()
                self.publisher.publish(self.msg)


def main(args=None):
    # Set up a transformer using:
    #   ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 base_link laser
    # Visualize using rviz2, add a 'LaserScan' display and choose topic '/scan' and style 'Points'
    #
    rclpy.init(args=args)
    lidar_node = LidarNode()
    rclpy.spin(lidar_node)
    lidar_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
