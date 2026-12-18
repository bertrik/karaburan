from types import SimpleNamespace

import lidar.lidar_node as driver
from lidar.lidar_node import LidarNode, MysteryLidar
import pytest


class _Time:

    def to_msg(self):
        return 'measurement-time'


class _Clock:

    def now(self):
        return _Time()


class _Publisher:

    def __init__(self):
        self.stamps = []

    def publish(self, msg):
        self.stamps.append(msg.header.stamp)


def _encoded_angle(angle):
    return round((angle + 640.0) * 64.0)


def test_completed_scan_is_stamped_before_publish():
    frame = bytearray(60)
    first_angle = _encoded_angle(350.0)
    last_angle = _encoded_angle(10.0)
    frame[6:8] = first_angle.to_bytes(2, 'little')
    frame[56:58] = last_angle.to_bytes(2, 'little')

    node = SimpleNamespace(
        get_clock=lambda: _Clock(),
        msg=SimpleNamespace(
            header=SimpleNamespace(stamp=None),
            ranges=[0.0] * MysteryLidar.RAYS_PER_ROTATION,
            intensities=[0.0] * MysteryLidar.RAYS_PER_ROTATION,
        ),
        publisher=_Publisher(),
    )

    LidarNode.process_frame(node, bytes(frame))

    assert node.publisher.stamps == ['measurement-time']


@pytest.mark.parametrize('first,last', [
    (-640.0, 10.0), (360.0, 10.0), (10.0, -640.0), (10.0, 380.0),
])
def test_invalid_packet_angles_do_not_stop_the_reader(first, last):
    frame = bytearray(60)
    frame[6:8] = _encoded_angle(first).to_bytes(2, 'little')
    frame[56:58] = _encoded_angle(last).to_bytes(2, 'little')
    # Invalid packets must return before accessing or publishing a scan.
    LidarNode.process_frame(SimpleNamespace(), bytes(frame))


@pytest.mark.parametrize('count', [2, 40])
def test_serial_read_retains_frames_from_latest_rotation(monkeypatch, count):
    frames = [bytes([0x55, 0xAA, index]) + bytes(57) for index in range(count)]

    class SerialBuffer:

        def __init__(self):
            self.data = b''.join(frames)
            self.reads = 0

        @property
        def in_waiting(self):
            return len(self.data)

        def read(self, count):
            result, self.data = self.data[:count], self.data[count:]
            self.reads += 1
            return result

    port = SerialBuffer()
    monkeypatch.setattr(driver.serial, 'Serial', lambda *args, **kwargs: port)
    lidar = MysteryLidar('/dev/test-lidar')

    # One rotation consists of 36 packets; retain distinct angles without an old backlog.
    for frame in frames[-36:]:
        assert lidar.poll() == frame
    assert port.reads == 1


def test_empty_serial_buffer_avoids_busy_polling(monkeypatch):
    sleeps = []
    port = SimpleNamespace(in_waiting=0)
    monkeypatch.setattr(driver.serial, 'Serial', lambda *args, **kwargs: port)
    monkeypatch.setattr(driver.time, 'sleep', sleeps.append)
    lidar = MysteryLidar('/dev/test-lidar')
    assert lidar.poll() is None
    assert sleeps == [0.005]
