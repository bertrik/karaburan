"""Exercise FollowGPSWaypoints and record geographically anchored evidence."""

import argparse
import json
import math
from pathlib import Path as FilePath
import signal
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import Point
from karaburan_navigation_tests.gps_geometry import enu, geographic, map_basis, scenario
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowGPSWaypoints
from nav_msgs.msg import Path
from navigation.gps_shuttle import make_geo_pose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from robot_localization.srv import FromLL
from sensor_msgs.msg import Imu, NavSatFix


class GpsRunner(Node):
    """Record GPS positions and transform Nav2 plans into the world ENU frame."""

    def __init__(self, route):
        super().__init__('gps_test_runner', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.route = route
        self.samples, self.plans, self.events = [], [], []
        self.yaw = None
        self.invalid = False
        self.transform = None
        self.last_plan_time = -math.inf
        self.current_waypoint = None
        self.client = ActionClient(self, FollowGPSWaypoints, '/follow_gps_waypoints')
        self.from_ll = self.create_client(FromLL, '/fromLL')
        self.navigation_state = self.create_client(GetState, '/waypoint_follower/get_state')
        self.create_subscription(NavSatFix, '/fix/valid', self.fix, 10)
        self.create_subscription(Imu, '/imu/data', self.imu, 10)
        self.create_subscription(Path, '/plan', self.plan, 10)

    def imu(self, message):
        """Use the simulated IMU's absolute ENU bow direction."""
        q = message.orientation
        if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
            self.invalid = True
            return
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y ** 2 + q.z ** 2))

    def fix(self, message):
        """Keep the geographic sensor evidence independent of EKF translation."""
        if not all(math.isfinite(v) for v in (message.latitude, message.longitude)):
            self.invalid = True
            return
        if message.status.status < 0 or self.yaw is None:
            return
        x, y = enu(message.latitude, message.longitude, self.route['origin'])
        stamp = message.header.stamp
        self.samples.append({'time': stamp.sec + stamp.nanosec / 1e9,
                             'x': x, 'y': y, 'yaw': self.yaw,
                             'latitude': message.latitude, 'longitude': message.longitude})

    def plan(self, message):
        """Store bounded plan history in the same frame as the map and GPS."""
        now = self.get_clock().now().nanoseconds / 1e9
        if self.transform is None or now - self.last_plan_time < 1.0:
            return
        origin, east, north = self.transform
        determinant = east.x * north.y - east.y * north.x
        points = []
        for item in message.poses:
            p = item.pose.position
            x, y = p.x - origin.x, p.y - origin.y
            points.append([(x * north.y - y * north.x) / determinant,
                           (east.x * y - east.y * x) / determinant])
        if points and all(math.isfinite(v) for p in points for v in p):
            self.plans.append({'time': now, 'points': points})
            self.last_plan_time = now
        elif points:
            self.invalid = True

    def spin_until(self, predicate, deadline):
        """Include readiness, services and action waits in the same wall deadline."""
        while rclpy.ok() and not predicate() and not self.invalid:
            if time.monotonic() >= deadline:
                raise TimeoutError('GPS scenario wall-clock deadline exceeded')
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.invalid:
            raise RuntimeError('Non-finite simulation state')

    def calibrate(self, deadline):
        """Resolve translation and rotation instead of assuming map equals world."""
        points = []
        for x, y in ((0, 0), (10, 0), (0, 10)):
            lat, lon = geographic(x, y, self.route['origin'])
            request = FromLL.Request()
            request.ll_point = GeoPoint(latitude=lat, longitude=lon, altitude=0.0)
            future = self.from_ll.call_async(request)
            self.spin_until(future.done, deadline)
            result = future.result()
            if result is None:
                raise RuntimeError('No geographic transform from /fromLL')
            points.append(result.map_point)
        basis = map_basis([[p.x, p.y] for p in points])
        if basis is None:
            return False
        self.transform = tuple(Point(x=p[0], y=p[1]) for p in basis)
        return True

    def feedback(self, message):
        """Retain transitions as evidence, never as proof of waypoint arrival."""
        index = message.feedback.current_waypoint
        if index != self.current_waypoint:
            self.events.append({'time': self.get_clock().now().nanoseconds / 1e9,
                                'waypoint': index, 'kind': 'waypoint_active'})
            self.current_waypoint = index

    def wait_for_navigation(self, deadline):
        """Wait for lifecycle activation; DDS action discovery alone is insufficient."""
        self.spin_until(lambda: bool(self.samples) and self.client.server_is_ready()
                        and self.from_ll.service_is_ready()
                        and self.navigation_state.service_is_ready(), deadline)
        while time.monotonic() < deadline:
            future = self.navigation_state.call_async(GetState.Request())
            self.spin_until(future.done, deadline)
            response = future.result()
            if response is not None and response.current_state.id == State.PRIMARY_STATE_ACTIVE:
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise TimeoutError('GPS scenario wall-clock deadline exceeded')

    def run(self, deadline):
        """Send one finite GPS action, retaining its actual completion status."""
        self.wait_for_navigation(deadline)
        while not self.calibrate(deadline):
            rclpy.spin_once(self, timeout_sec=0.1)
        route = self.route['route']
        goal = FollowGPSWaypoints.Goal()
        goal.number_of_loops = 0
        goal.gps_poses = [make_geo_pose(point, route[min(index + 1, len(route) - 1)])
                          for index, point in enumerate(route)]
        # A closed route finishes facing its first departure heading.
        if route[-1] == route[0]:
            goal.gps_poses[-1] = make_geo_pose(route[-1], route[1])
        elif len(route) > 1:
            goal.gps_poses[-1].orientation = goal.gps_poses[-2].orientation
        future = self.client.send_goal_async(goal, feedback_callback=self.feedback)
        self.spin_until(future.done, deadline)
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('FollowGPSWaypoints goal rejected')
        result = handle.get_result_async()
        try:
            self.spin_until(result.done, deadline)
        except (TimeoutError, RuntimeError):
            handle.cancel_goal_async()
            raise
        response = result.result()
        return (response is not None and response.status == GoalStatus.STATUS_SUCCEEDED
                and not response.result.missed_waypoints)


def main(args=None):
    """Write partial trace evidence on a navigation failure or deadline."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', required=True)
    parser.add_argument('--output', type=FilePath, required=True)
    parser.add_argument('--timeout', type=float, default=90)
    options = parser.parse_args(args)
    share = FilePath(get_package_share_directory('karaburan_simulation'))
    config = json.loads((share / 'config/ravensberg_mvp.json').read_text())
    route = scenario(options.scenario, config)
    rclpy.init()
    node = GpsRunner(route)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(
        RuntimeError('GPS runner terminated by suite deadline')))
    started = time.monotonic()
    report = {'scenario': options.scenario, 'route': route, 'action_succeeded': False}
    try:
        report['action_succeeded'] = node.run(started + options.timeout)
    except Exception as error:  # Preserve diagnostics for failed ROS service/action calls.
        report['error'] = str(error)
    finally:
        report.update(samples=node.samples, plans=node.plans, events=node.events,
                      finite_state=not node.invalid, wall_seconds=time.monotonic() - started)
        options.output.write_text(json.dumps(report, allow_nan=False), encoding='utf-8')
        node.destroy_node()
        rclpy.shutdown()
    return 0 if report['action_succeeded'] else 1
