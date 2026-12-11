# Raspberry Pi 3 boat runtime

Measurements were taken on 11 December 2026 on the physical Raspberry Pi 3
Model B+ running Ubuntu 24.04 ARM64 and ROS 2 Jazzy. The boat was stationary
indoors, with the ICM-20948 and the CP2102 USB LiDAR connected. GPS had no fix.
CPU percentages below refer to the whole four-core machine; 100% means all
four cores are busy. Individual process measurements use 100% per core.

## Findings and changes

The original separate-process launch saturated the machine at approximately
99% CPU without a navigation goal. CPU pressure was high, while memory and I/O
pressure were low and temperatures were approximately 47–52 degrees Celsius.
The lifecycle manager consumed approximately 45% of one core, individual Nav2
servers approximately 16–30%, and SLAM approximately 32%. Fast DDS transport
threads accounted for substantial work. The raw IMU alone previously reached
30 Hz; full-stack CPU contention caused slower sampling and heartbeat failures.

The physical boat now defaults to:

- Cyclone DDS (`navigation_rmw:=rmw_cyclonedds_cpp`).
- Seven Nav2 servers and the lifecycle manager in one
  `component_container_isolated` (`navigation_composition:=true`).
- Global costmap updates and publications at 1 Hz, instead of implicit Nav2
  defaults. Planning remains on demand with Smac Hybrid-A* and a 100 m square,
  0.1 m resolution global grid.
- Local costmap publications at 2 Hz. Internal local costmap updates and the
  path controller remain at 10 Hz; collision monitoring remains enabled.
- SLAM map-to-odom transforms at 10 Hz, matching the EKF rate, instead of 50 Hz.
- Two Python executor workers for reverse recovery and on-demand planning.
- A 5 ms idle LiDAR poll interval, retaining the bounded, one-rotation packet
  buffer. Complete LiDAR scans remain approximately 5.8 Hz with 576 rays.

Both execution modes use the same server parameters and command remappings.
The controller and planner YAML files are also passed to the container itself:
their child costmap nodes otherwise silently fall back to default parameters
when loaded as components. Lifecycle ownership, ordering, and the 4 second
bond timeout are preserved. Controller debug logging is no longer forced.

Composition alone did not solve saturation. Restricting Fast DDS to UDP or
localhost also did not provide a reliable solution. Even after the rate
changes, a Fast DDS run initially became active but lost the SLAM heartbeat
after approximately 82 seconds. An instantaneous lifecycle check is therefore
insufficient evidence of stability.

The original installed navigation configuration differed from the current
source (including NavFn versus Smac). The final deployment rebuilds navigation
from source, so these measurements are whole-stack comparisons rather than an
isolated benchmark of a single change.

## Deployment and diagnostics

On a normally administered Jazzy installation:

```bash
sudo apt-get install ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-rclcpp-components
cd ~/karaburan/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --executor sequential
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch karaburan_bringup boat.launch.py
```

On this Pi, sudo requires an interactive password. The official ARM64 Cyclone
DDS and Iceoryx Debian packages were instead downloaded with the signed ROS apt
index and extracted under `/home/pi/ros-dependencies/cyclonedds_binary`.
Its library paths and package prefix are provided by `setup.bash` in that
directory. A `local_setup.bash` under its extracted Jazzy prefix allows colcon
to chain it into `ros_ws/install/setup.bash`, alongside the existing Madgwick
binary underlay. No system libraries were overwritten and no C++ compilation
was performed on the Pi.

The validation launch is managed by the user service `karaburan-boat.service`
with a 600 MiB memory limit and an increased OOM score to protect SSH. It is a
transient test service, not a boot installation. Useful commands are:

```bash
source ~/karaburan/ros_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
systemctl --user status karaburan-boat.service --no-pager
ros2 lifecycle get /planner_server
ros2 lifecycle get /collision_monitor
ros2 topic hz /imu/data_raw --qos-reliability best_effort
ros2 topic hz /scan --qos-reliability best_effort
```

Run diagnostic subscriptions sparingly: discovery and Python subscribers also
consume significant CPU and RAM on this board. A normalized filtered quaternion
and plausible acceleration confirm message consistency, not calibrated heading
accuracy. Six-axis Madgwick has no absolute yaw reference.

## Hardware decision

A Pi 3 is useful for sensor integration and a bounded stationary demonstration.
Successful activation and nominal 30 Hz IMU publication do not establish enough
capacity for outdoor mapping, repeated path searches, recording, and remote
visualization together. An indoor run without GPS cannot validate an autonomous
route or navigation accuracy.

For the boat's next deployment, prefer a Pi 5 with at least 4 GB RAM, active
cooling, and a suitable power supply. This is a capacity recommendation; no Pi 5
was available for a direct benchmark. Its official specification is a quad-core
2.4 GHz Cortex-A76, and Raspberry Pi recommends active cooling for sustained
performance. See the [Pi 5 specification](https://www.raspberrypi.com/products/raspberry-pi-5/)
and the [Nav2 composition guidance](https://docs.nav2.org/tuning/index.html).
