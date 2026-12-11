#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /karaburan/ros_ws/install/setup.bash
set -u

python3 -m compileall -q /karaburan/ros_ws/src
python3 -c 'from navigation.gps_shuttle import GpsRoute'
python3 -c 'from lidar.lidar_node import FrameExtractor'
colcon test --event-handlers console_direct+
colcon test-result --verbose
ros2 launch karaburan_bringup storage.launch.py --show-args >/tmp/storage-args.txt
ros2 launch karaburan_bringup measurement_instruments.launch.py --show-args >/tmp/instrument-args.txt
ros2 launch icm20948 icm20948.launch.py --show-args >/tmp/icm20948-args.txt
ros2 launch karaburan_bringup imu.launch.py --show-args >/tmp/imu-args.txt
ros2 launch boatcontrol boatcontrol.launch.py --show-args >/tmp/boatcontrol-args.txt
ros2 launch navigation nav2_stack.launch.py --show-args >/tmp/navigation-args.txt
ros2 launch navigation nav2_stack.launch.py use_composition:=true --show-args \
    >/tmp/navigation-composed-args.txt
grep -q 'use_composition' /tmp/navigation-composed-args.txt
ros2 launch karaburan_ui leaflet_map.launch.py --show-args >/tmp/leaflet-map-args.txt
ros2 launch karaburan_simulation ravensberg.launch.py --show-args \
    >/tmp/ravensberg-args.txt
grep -q '/dev/ttyS0' /tmp/boatcontrol-args.txt
grep -q 'motor_serial_port' \
    /karaburan/ros_ws/install/karaburan_bringup/share/karaburan_bringup/launch/boat.launch.py
grep -q "default_value='/dev/ttyS0'" \
    /karaburan/ros_ws/install/karaburan_bringup/share/karaburan_bringup/launch/boat.launch.py

for executable in \
    "tempreader tempreaderNode" \
    "sonar sonar_node" \
    "lidar lidar_node" \
    "icm20948 icm20948_node" \
    "imu_filter_madgwick imu_filter_madgwick_node" \
    "vl53l0x vl53l0x_node" \
    "bt785 bt785_node" \
    "navigation gps_shuttle" \
    "navigation gps_four_point_route"; do
    package="${executable%% *}"
    name="${executable##* }"
    ros2 pkg executables "$package" | grep -q "$name"
done

ravensberg_root=/tmp/ravensberg-mvp
ros2 run karaburan_simulation generate_ravensberg_scenario \
    --debug-only --output-dir "$ravensberg_root"
test -s "$ravensberg_root/seed_0001_metadata.json"
test -s "$ravensberg_root/seed_0001_geometry.svg"
test ! -e "$ravensberg_root/ravensberg_mvp.sdf"

bag_root=/tmp/karaburan-test-bags
rm -rf "$bag_root"
mkdir -p "$bag_root"

ros2 topic pub -r 5 /fix sensor_msgs/msg/NavSatFix \
    "{header: {frame_id: gps_link}, latitude: 52.0, longitude: 5.0, altitude: 0.0}" \
    >/tmp/test-publisher.log 2>&1 &
publisher_pid=$!

set +e
timeout --signal=INT --kill-after=5s 9s \
    ros2 launch karaburan_bringup storage.launch.py \
        enabled:=true \
        profile:=minimal \
        output_dir:="$bag_root" \
        bag_prefix:=docker-test \
        start_delay:=0.5 \
        max_bag_duration:=4 \
        max_bag_size:=0 \
        >/tmp/storage-launch.log 2>&1
launch_status=$?
set -e

kill -INT "$publisher_pid" 2>/dev/null || true
wait "$publisher_pid" 2>/dev/null || true

if [[ "$launch_status" -ne 0 && "$launch_status" -ne 124 ]]; then
    cat /tmp/storage-launch.log
    exit "$launch_status"
fi

bag_dir="$(find "$bag_root" -mindepth 1 -maxdepth 1 -type d | head -n 1)"
if [[ -z "$bag_dir" ]] || ! find "$bag_dir" -name '*.mcap' -type f -size +0c | grep -q .; then
    cat /tmp/storage-launch.log
    echo 'No non-empty MCAP file was produced' >&2
    exit 1
fi

ros2 bag info "$bag_dir"
echo "Docker ROS 2 launch and MCAP smoke test passed: $bag_dir"
