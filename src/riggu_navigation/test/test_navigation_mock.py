# Copyright 2026 Tarun Tom
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
navigation.launch.py on bringup mode:=mock with the sim reference map.

The mock robot's odometry is exact and starts at the map origin, so odom -> laser is
its true pose: the test raycasts /scan from it on maps/house.yaml. Nav2 must drive the
robot to GOAL through twist_mux and the collision monitor; on the way the joystick
takes over for a moment (twist_mux must pass the pad command, not Nav2's).
"""

import math
import os
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros
import yaml

MAP_YAML = os.path.join(get_package_share_directory('riggu_navigation'), 'maps', 'house.yaml')
GOAL = (1.2, 1.0, math.pi / 2)   # map frame, spawn room (1.6 m and a quarter turn away)
BEAMS = 180
RANGE_MAX = 8.0
JOY = 0.3                        # rad/s pad turn while overriding


class Grid:
    """Occupancy of a map_server map, for raycasting."""

    def __init__(self, path):
        with open(path, encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        with open(os.path.join(os.path.dirname(path), meta['image']), 'rb') as f:
            assert f.readline().strip() == b'P5'
            line = f.readline()
            while line.startswith(b'#'):
                line = f.readline()
            self.width, self.height = (int(v) for v in line.split())
            f.readline()
            pixels = f.read()
        below = (1.0 - meta['occupied_thresh']) * 255
        # row 0 of the image is the top (max y): flip to j = 0 at the bottom
        self.occupied = [[pixels[(self.height - 1 - j) * self.width + i] < below
                          for i in range(self.width)] for j in range(self.height)]
        self.res, self.origin = meta['resolution'], meta['origin']

    def raycast(self, x, y, yaw):
        """BEAMS ranges (angle_min -pi) from (x, y, yaw) to the first occupied cell."""
        ranges = []
        steps = int(RANGE_MAX / self.res)
        for k in range(BEAMS):
            angle = yaw - math.pi + k * 2 * math.pi / BEAMS
            dx, dy = math.cos(angle) * self.res, math.sin(angle) * self.res
            px, py = x - self.origin[0], y - self.origin[1]
            hit = math.inf
            for n in range(1, steps):
                i, j = int((px + n * dx) / self.res), int((py + n * dy) / self.res)
                if not (0 <= i < self.width and 0 <= j < self.height):
                    break
                if self.occupied[j][i]:
                    hit = n * self.res
                    break
            ranges.append(hit)
        return ranges


@pytest.mark.launch_test
def generate_test_description():
    """Mock bring-up plus navigation.launch.py on the sim map."""
    def include(pkg, name, args):
        return IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare(pkg), 'launch', name]),
            launch_arguments=args.items())
    return LaunchDescription([
        # imu:=false: the mock IMU reads a constant zero yaw rate, which the EKF would
        # fuse against the wheels and the robot could not turn in odom
        include('riggu_bringup', 'bringup.launch.py', {'mode': 'mock', 'imu': 'false'}),
        include('riggu_navigation', 'navigation.launch.py', {'map': MAP_YAML}),
        launch_testing.actions.ReadyToTest(),
    ])


def yaw_of(q):
    """Yaw of a geometry_msgs Quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TestNavigationMock(unittest.TestCase):
    """Nav2 drives the mock robot to a goal; the pad overrides it on the way."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_navigation_mock')
        cls.grid = Grid(MAP_YAML)
        cls.tf = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf, cls.node)
        cls.scan_pub = cls.node.create_publisher(LaserScan, '/scan', 10)
        cls.joy_pub = cls.node.create_publisher(TwistStamped, '/cmd_vel_joy', 10)
        cls.initial_pub = cls.node.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        cls.cmd = {}
        for topic in ('/cmd_vel_nav', '/cmd_vel_mux', '/cmd_vel_safe'):
            cls.node.create_subscription(
                TwistStamped, topic, lambda m, t=topic: cls.cmd.__setitem__(t, m), 10)
        cls.node.create_timer(0.1, cls.publish_scan)

    @classmethod
    def laser_pose(cls):
        """(x, y, yaw) of the laser in odom (= map: exact mock odometry from the origin)."""
        try:
            t = cls.tf.lookup_transform('odom', 'laser', Time())
        except tf2_ros.TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    @classmethod
    def publish_scan(cls):
        pose = cls.laser_pose()
        if pose is None:
            return
        scan = LaserScan()
        scan.header.stamp = cls.node.get_clock().now().to_msg()
        scan.header.frame_id = 'laser'
        scan.angle_min = -math.pi
        scan.angle_increment = 2 * math.pi / BEAMS
        scan.angle_max = scan.angle_min + scan.angle_increment * (BEAMS - 1)
        scan.scan_time = 0.1
        scan.range_min, scan.range_max = 0.05, RANGE_MAX
        scan.ranges = cls.grid.raycast(*pose)
        cls.scan_pub.publish(scan)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def wait_active(self, name, timeout):
        client = self.node.create_client(GetState, f'/{name}/get_state')
        self.assertTrue(client.wait_for_service(timeout_sec=timeout), f'no {name}')

        def active():
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
            result = future.result()
            return result is not None and result.current_state.label == 'active'
        self.assertTrue(self.spin_until(active, timeout), f'{name} not active')

    def base_pose(self):
        t = self.tf.lookup_transform('odom', 'base_footprint', Time())
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def override_with_joy(self, seconds):
        """Publish a pad turn; return the /cmd_vel_mux angular z seen meanwhile."""
        seen = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = TwistStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_footprint'
            msg.twist.angular.z = JOY
            self.joy_pub.publish(msg)
            self.spin_until(lambda: False, 0.05)
            if '/cmd_vel_mux' in self.cmd:
                seen.append(self.cmd['/cmd_vel_mux'].twist)
        return seen

    def test_goal_with_joystick_override(self):
        # AMCL first: the global costmap (and so Nav2) waits for map -> base_footprint
        self.wait_active('amcl', 90.0)
        self.assertTrue(self.spin_until(lambda: self.laser_pose() is not None, 30.0))

        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.header.stamp = self.node.get_clock().now().to_msg()
        initial.pose.pose.orientation.w = 1.0
        initial.pose.covariance[0] = initial.pose.covariance[7] = 0.01
        initial.pose.covariance[35] = 0.01
        self.initial_pub.publish(initial)
        self.assertTrue(self.spin_until(
            lambda: self.tf.can_transform('map', 'base_footprint', Time()), 30.0),
            'no map -> base_footprint')
        self.wait_active('bt_navigator', 90.0)
        self.spin_until(lambda: False, 3.0)  # costmaps take the first scans

        client = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')
        self.assertTrue(client.wait_for_server(timeout_sec=30.0))
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL[:2]
        goal.pose.pose.orientation.z = math.sin(GOAL[2] / 2)
        goal.pose.pose.orientation.w = math.cos(GOAL[2] / 2)
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=10.0)
        handle = sent.result()
        self.assertTrue(handle is not None and handle.accepted, 'goal rejected')
        result = handle.get_result_async()

        # Nav2 drives: its commands come out of the smoother and through the mux
        self.assertTrue(self.spin_until(
            lambda: '/cmd_vel_safe' in self.cmd and '/cmd_vel_nav' in self.cmd and (
                abs(self.cmd['/cmd_vel_nav'].twist.linear.x) > 0.02
                or abs(self.cmd['/cmd_vel_nav'].twist.angular.z) > 0.05), 30.0),
            'Nav2 never commanded motion')

        # The pad takes over: twist_mux passes its command, not Nav2's
        seen = self.override_with_joy(1.5)
        tail = seen[len(seen) // 2:]
        self.assertTrue(tail, 'no /cmd_vel_mux while overriding')
        for twist in tail:
            self.assertAlmostEqual(twist.angular.z, JOY, places=3)
            self.assertAlmostEqual(twist.linear.x, 0.0, places=3)

        self.assertTrue(self.spin_until(result.done, 150.0), 'goal not reached in time')
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
        x, y, yaw = self.base_pose()
        dyaw = math.atan2(math.sin(yaw - GOAL[2]), math.cos(yaw - GOAL[2]))
        self.assertLess(math.hypot(x - GOAL[0], y - GOAL[1]), 0.2, f'ended at {x:.2f} {y:.2f}')
        self.assertLess(abs(dyaw), 0.3)
        self.assertTrue(self.tf.can_transform('map', 'odom', Time(),
                                              timeout=Duration(seconds=1.0)))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Every process exits cleanly."""

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
