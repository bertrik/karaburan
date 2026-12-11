# ICM-20948 IMU

ROS 2 driver for the ICM-20948 detected on Karaburan's Raspberry Pi 3 Model B+
at `/dev/i2c-1`, address `0x69` (decimal `105`). The driver checks `WHO_AM_I`
for `0xEA` before configuring the sensor. It uses `smbus2`, with no vendor SDK.

## Build and run

Enable I2C on the Pi and give the ROS user access to `/dev/i2c-1` through the
`i2c` group. The existing `pi` user already has this membership. Stop any other
driver using this physical sensor: startup resets and configures the chip.

From the repository root on the Pi, with ROS 2 sourced:

```bash
cd ros_ws
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --packages-select icm20948
source install/setup.bash
ros2 launch icm20948 icm20948.launch.py
```

In a second sourced shell:

```bash
ros2 topic echo /imu/data_raw --qos-reliability best_effort
ros2 topic hz /imu/data_raw
```

The standalone launch starts only the sensor. To include it in the optional
instrument launch instead:

```bash
ros2 launch karaburan_bringup measurement_instruments.launch.py icm20948_enabled:=true
```

The boat launch enables the IMU and its orientation filter by default.
Simulation keeps the physical IMU disabled by default. Both launches accept
`with_icm20948:=true` (or `false` to disable),
`icm20948_bus:=1`, `icm20948_address:=105`, and `icm20948_rate_hz:=30.0`.
The navigation and full recording profiles include `/imu/data_raw` and
`/imu/data`. Run only one driver against the physical sensor. The boat launch
owns both IMU nodes; do not run a standalone IMU service alongside it.

The production pipeline can also be started without navigation or actuators:

```bash
ros2 launch karaburan_bringup imu.launch.py
```

Install the orientation filter with the workspace dependencies (`rosdep
install` above), or on Ubuntu with:

```bash
sudo apt-get install ros-jazzy-imu-filter-madgwick
```

If the filter is built in a separate workspace, source its `install/setup.bash`
before rebuilding the project. The rebuilt project setup chains this underlay
automatically. When upgrading an existing Pi, retire the former standalone
service before using the boat launch to avoid opening the sensor twice:

```bash
systemctl --user disable --now karaburan-icm20948.service
```

On the current Pi, the official ARM64 `imu_filter_madgwick` 2.1.6 binary package
is unpacked in a user-owned underlay because `pi` has no passwordless sudo.
The project workspace setup already chains this underlay. When rebuilding in
a fresh shell on that Pi, source it first:

```bash
source /home/pi/ros-dependencies/imu_filter_madgwick_binary/setup.bash
cd /home/pi/karaburan/ros_ws
colcon build --packages-select icm20948 karaburan_bringup --executor sequential
source install/setup.bash
```

## Interface

| Parameter | Default | Meaning |
| --- | --- | --- |
| `i2c_bus` | `1` | Linux I2C bus number |
| `i2c_address` | `105` | Decimal address: `104` or `105` |
| `rate_hz` | `30.0` | Polling frequency, greater than zero and at most 100 Hz |
| `frame_id` | `imu_link` | Sensor coordinate frame |
| `topic` | `/imu/data_raw` | `sensor_msgs/msg/Imu` output |

These parameters are read at startup. The topic uses sensor-data QoS (best
effort, volatile). Each message has a ROS timestamp, acceleration in m/s²
(including gravity), and angular velocity in rad/s. Axes follow the chip's
right-handed sensor frame; provide a static transform from the mounting frame
to the boat frame as appropriate for the actual installation.

The driver configures ±2 g and ±250 degrees/s ranges, digital low-pass filters
(configuration 3), and approximately 100 Hz hardware sampling. It publishes
at 30 Hz by default, matching the retired driver's configured publication
frequency. Internal sensor sampling does not cause additional polling on the Pi.
Only fresh samples are published; slower polling drops intermediate samples. I2C failures
skip the sample and produce a throttled error; polling resumes automatically.
Startup identity or bus errors fail immediately, and shutdown closes the bus.

The raw driver does not fuse orientation or publish a magnetometer. Orientation is
marked unavailable (`orientation_covariance[0] = -1`), and acceleration and
angular velocity covariances are zero (unknown). Calibration and mounting
transforms are required for the actual installation. The bringup pipeline uses
the standard `imu_filter_madgwick` package with `use_mag: false`,
`world_frame: enu`, and TF publishing disabled to produce `/imu/data`.
Gravity remains in the acceleration vector for the EKF to remove. Roll and
pitch follow gravity; yaw is relative and drifts without an absolute heading
reference. No calibration values from the retired sensor are applied.

Register definitions and scaling follow the
[TDK ICM-20948 datasheet](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000189-icm-20948-v1.5.pdf).

## Tests

```bash
colcon test --packages-select icm20948 --event-handlers console_direct+
colcon test-result --verbose
```

Tests use a fake I2C bus and a ROS publisher/subscriber pair; they require no
attached sensor. The repository Docker check builds and tests this package.
