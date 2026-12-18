"""ICM-20948 banked register access (TDK DS-000189, sections 8 and 10)."""

import math
import struct
import time

from smbus2 import SMBus


class ICM20948:
    """Read acceleration and angular velocity without enabling the DMP or magnetometer."""

    def __init__(self, bus=1, address=0x69):
        if bus < 0 or address not in (0x68, 0x69):
            raise ValueError('Expected a nonnegative I2C bus and address 0x68 or 0x69')
        self.address = address
        self.bus = SMBus(bus)
        try:
            self._bank(0)
            identity = self.bus.read_byte_data(address, 0x00)
            if identity != 0xEA:
                raise RuntimeError(f'ICM-20948 WHO_AM_I: expected 0xea, got {identity:#04x}')
            self._write(0x06, 0x80)  # Reset to a known configuration.
            time.sleep(0.1)
            self._bank(0)
            self._write(0x06, 0x01)  # Wake up; automatically select the best clock.
            self._write(0x07, 0x00)  # Enable all accelerometer and gyroscope axes.
            self._write(0x05, 0x00)  # Continuous sampling, no low-power cycling.
            self._bank(2)
            self._write(0x01, 0x19)  # Gyro: +/-250 deg/s, DLPF enabled, config 3.
            self._write(0x14, 0x19)  # Accel: +/-2 g, DLPF enabled, config 3.
            self._write(0x00, 10)  # Gyro output rate: approximately 100 Hz.
            self._write(0x10, 0)
            self._write(0x11, 10)  # Accel output rate: 1125 / 11 ~= 102 Hz.
            self._bank(0)
            time.sleep(0.1)
        except Exception:
            self.close()
            raise

    def _write(self, register, value):
        self.bus.write_byte_data(self.address, register, value)

    def _bank(self, bank):
        self._write(0x7F, bank << 4)

    def read(self):
        """Return (m/s^2, rad/s) sensor-axis tuples, or None without fresh data."""
        if not self.bus.read_byte_data(self.address, 0x1A) & 0x01:
            return None
        # One contiguous transaction keeps the six signed, big-endian axes together.
        data = self.bus.read_i2c_block_data(self.address, 0x2D, 12)
        if len(data) != 12:
            raise OSError(f'Short ICM-20948 sample: {len(data)} bytes')
        axes = struct.unpack('>6h', bytes(data))
        acceleration = tuple(value * 9.80665 / 16384.0 for value in axes[:3])
        angular_velocity = tuple(math.radians(value / 131.0) for value in axes[3:])
        return acceleration, angular_velocity

    def close(self):
        """Release the I2C device handle."""
        self.bus.close()
