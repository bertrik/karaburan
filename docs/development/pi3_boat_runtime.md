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
- Nav2 container niceness 5, so IMU, LiDAR, and localization callbacks retain
  normal scheduling priority. This uses `nice`, not privileged real-time scheduling.
- A 5 ms idle LiDAR poll interval, retaining the bounded, one-rotation packet
  buffer. Complete LiDAR scans remain approximately 5.8 Hz with 576 rays.

A malformed serial packet also exposed an existing negative-angle indexing
bug: it could terminate the LiDAR reader thread while leaving the ROS process
alive. Packet length and angle bounds are now checked before updating a scan.
Regression tests cover invalid angles on both ends of a packet.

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

## Runtime validation

With composition, Cyclone DDS, and the reduced update rates, a 330 second run
completed without lifecycle resets. All eight managed nodes were active, but
the raw IMU still averaged only 29.33 Hz with a 145 ms maximum sample interval;
whole-machine CPU averaged 86.15%. That did not satisfy the sampling target.

Lowering the Nav2 container's CPU priority then gave 30.015 Hz raw and
30.016 Hz filtered IMU data in a 30 second comparison, with a 54 ms maximum
sample interval. CPU averaged 79.87% and LiDAR produced 5.60 complete scans/s.
All lifecycle nodes remained active. This is scheduling headroom, not a
hard real-time guarantee.

The final 180 second priority test measured **29.986 Hz on both IMU topics**,
with a 71 ms maximum sample interval. LiDAR produced **5.615 scans/s**, with 576
valid returns in the last scan; its maximum scan interval was 664 ms. Total CPU
averaged **80.72%**. The boat service used approximately **396 MiB**, with about
221 MiB available system RAM. All eight lifecycle nodes were active and the
complete service journal contained no heartbeat failures, lifecycle resets,
exceptions, or errors over more than eleven minutes of active Nav2 operation.
The remaining CPU pressure and occasional scan gaps still leave little margin.

A subsequent fresh service start applied niceness 5 automatically from the
installed launch file. In that 120 second check, both IMU topics measured
29.988 Hz, LiDAR measured 5.641 scans/s, all managed nodes were active, and
the new service journal contained no errors. No manual priority adjustment
was needed after the restart. The service remains running with this launch.

A planner-only `ComputePathToPose` request one metre ahead succeeded in
0.323 seconds with seven path poses and error code zero. No navigation goal
or motor command was sent. Live parameter queries confirmed a 100 m global
grid at 0.1 m resolution, 1 Hz global updates, 10 Hz local updates, 2 Hz local
publications, and a 30 Hz IMU timer.

The eight LiDAR data-path tests also passed directly on ARM64. The final complete
local CI succeeded: the Docker image was built with `--pull --no-cache`, and its
test container reported **121 tests, zero errors, zero failures, and four skips**,
with no warnings. Launch validation and the MCAP recording/inspection smoke test
also passed. All 52 external rosdep keys resolve and the affected packages are
included in GitHub Actions. A procfs teardown-test race was corrected so that
both ENOENT on open and ESRCH on read correctly represent an exited process.

Python lint tests use multiprocessing's `spawn` start method because ROS imports
can start background threads. Shared pytest configuration treats warnings as
errors; this avoids Python 3.12's unsafe-fork warning without suppressing it or
relaxing any ROS lint rules.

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

For the current boat configuration, recommend a **Pi 5 with 1 GB RAM**, active
cooling, and a suitable power supply. The measured bottleneck is CPU capacity:
the existing 1 GB Pi 3 runs the optimized stack without a measured memory
shortage. The boat service used approximately 396 MiB, with about 221 MiB of
system RAM still available during the final priority test.

More RAM is **optional reserve** for larger maps, additional nodes, or future
expansion. The measurements do not establish a 2 GB or 4 GB minimum. Peak memory
use during prolonged outdoor operation with a growing map has not been measured;
this remains a validation limit rather than evidence that 1 GB is insufficient.
The indoor run without GPS also does not validate an autonomous route or
navigation accuracy.

No Pi 5 was available for a direct benchmark. The upgrade recommendation targets
its stronger CPU; its official specification is a quad-core 2.4 GHz Cortex-A76.
Raspberry Pi recommends active cooling for sustained performance. See the
[Pi 5 specification](https://www.raspberrypi.com/products/raspberry-pi-5/) and the
[Nav2 composition guidance](https://docs.nav2.org/tuning/index.html).
