"""Exercise identity checks, sensor configuration and signed sample conversion."""

import math
import struct

from icm20948 import driver
import pytest


class FakeBus:

    def __init__(self):
        self.bank = 0
        self.writes = []
        self.closed = False
        self.identity = 0xEA
        self.ready = 1
        self.data = list(struct.pack('>6h', 16384, -16384, 0, 131, -131, -32768))

    def write_byte_data(self, address, register, value):
        assert address == 0x69
        self.writes.append((self.bank, register, value))
        if register == 0x7F:
            self.bank = value >> 4

    def read_byte_data(self, address, register):
        assert address == 0x69 and self.bank == 0
        return {0: self.identity, 0x1A: self.ready}[register]

    def read_i2c_block_data(self, address, register, count):
        assert (address, self.bank, register, count) == (0x69, 0, 0x2D, 12)
        return self.data

    def close(self):
        self.closed = True


@pytest.fixture
def bus(monkeypatch):
    fake = FakeBus()
    monkeypatch.setattr(driver, 'SMBus', lambda number: fake)
    monkeypatch.setattr(driver.time, 'sleep', lambda seconds: None)
    return fake


def test_configuration_and_signed_si_units(bus):
    sensor = driver.ICM20948()
    assert (2, 0x01, 0x19) in bus.writes
    assert (2, 0x14, 0x19) in bus.writes
    assert (0, 0x06, 0x01) in bus.writes
    assert (0, 0x07, 0x00) in bus.writes
    acceleration, velocity = sensor.read()
    assert acceleration == pytest.approx((9.80665, -9.80665, 0))
    assert velocity == pytest.approx((math.pi / 180, -math.pi / 180,
                                      math.radians(-32768 / 131)))
    sensor.close()
    assert bus.closed


def test_wrong_identity_closes_bus_without_reset(bus):
    bus.identity = 0x68
    with pytest.raises(RuntimeError, match='WHO_AM_I'):
        driver.ICM20948()
    assert bus.closed
    assert not any(register == 0x06 for _, register, _ in bus.writes)


def test_configuration_failure_closes_bus(bus, monkeypatch):
    def fail(*args):
        raise OSError('Disconnected')

    monkeypatch.setattr(bus, 'write_byte_data', fail)
    with pytest.raises(OSError):
        driver.ICM20948()
    assert bus.closed


def test_not_ready_and_short_read(bus):
    sensor = driver.ICM20948()
    bus.ready = 0
    assert sensor.read() is None
    bus.ready = 1
    bus.data = [0] * 11
    with pytest.raises(OSError, match='Short'):
        sensor.read()


def test_invalid_address_does_not_open_bus(monkeypatch):
    def unexpected_open(*args):
        pytest.fail('Bus must not be opened for invalid parameters')

    monkeypatch.setattr(driver, 'SMBus', unexpected_open)
    with pytest.raises(ValueError):
        driver.ICM20948(address=0x70)
