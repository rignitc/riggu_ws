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
Headless Gazebo smoke test: spawn, drive through the cmd_vel chain, odometry moves.

sim.launch.py headless:=true; /cmd_vel_nav -> twist_mux -> collision_monitor ->
diff_drive_controller (gz_ros2_control). /odom, /odometry/filtered and gz ground truth
(`gz model -m riggu -p`) must all move forward and agree.
Skipped unless RIGGU_SIM_TEST=1 (slow, needs gz rendering for the lidar): CI runs it
as its own step.
"""

import math
import os
import re
import subprocess
import time
import unittest

from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

CONTROLLERS = {'joint_state_broadcaster', 'imu_sensor_broadcaster', 'diff_drive_controller'}
SPAWN_X = 2.5
SPEED = 0.2      # m/s
DISTANCE = 0.5   # m, driven on /odom


@pytest.mark.launch_test
@unittest.skipUnless(os.environ.get('RIGGU_SIM_TEST') == '1', 'set RIGGU_SIM_TEST=1')
def generate_test_description():
    """Launch the headless sim."""
    sim = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('riggu_gazebo'), 'launch', 'sim.launch.py']),
        launch_arguments={'headless': 'true', 'rviz': 'false', 'x': str(SPAWN_X)}.items())
    return LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


def truth():
    """Return riggu's gz world (x, y), or None."""
    try:
        out = subprocess.run(['gz', 'model', '-m', 'riggu', '-p'], capture_output=True,
                             text=True, timeout=10).stdout
    except subprocess.TimeoutExpired:
        return None
    match = re.search(r'Pose.*\n\s*\[(\S+) (\S+) (\S+)\]', out)
    return (float(match[1]), float(match[2])) if match else None


class TestSimSmoke(unittest.TestCase):
    """Checks against the running headless sim."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'test_sim_smoke', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.latest = {}
        for topic, msg_type in (('/odom', Odometry), ('/odometry/filtered', Odometry),
                                ('/scan', LaserScan)):
            cls.node.create_subscription(
                msg_type, topic, lambda msg, t=topic: cls.latest.__setitem__(t, msg), 10)
        cls.nav = cls.node.create_publisher(TwistStamped, '/cmd_vel_nav', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, predicate, timeout):
        """Spin until predicate() is truthy; return its last value."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            result = predicate()
            if result:
                return result
        return predicate()

    def active_controllers(self):
        """Names of the active controllers, or an empty set."""
        client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        try:
            if not client.wait_for_service(timeout_sec=1.0):
                return set()
            future = client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
            if future.result() is None:
                return set()
            return {c.name for c in future.result().controller if c.state == 'active'}
        finally:
            self.node.destroy_client(client)

    def test_1_spawned(self):
        active = self.spin_until(lambda: CONTROLLERS <= self.active_controllers(), 180)
        self.assertTrue(active, f'active: {self.active_controllers()}')
        self.spin_until(lambda: {'/scan', '/odom'} <= self.latest.keys(), 30)
        pose = truth()
        self.assertIsNotNone(pose, 'gz model -m riggu -p: no pose')
        self.assertAlmostEqual(pose[0], SPAWN_X, delta=0.05)
        scan = self.latest.get('/scan')
        self.assertIsNotNone(scan, 'no /scan')
        self.assertGreater(sum(math.isfinite(r) for r in scan.ranges), 100, 'scan sees nothing')

    def test_2_drive_moves_odometry(self):
        self.spin_until(lambda: {'/odom', '/odometry/filtered'} <= self.latest.keys(), 30)
        odom0 = self.latest['/odom'].pose.pose.position
        ekf0 = self.latest['/odometry/filtered'].pose.pose.position
        truth0 = truth()
        cmd = TwistStamped()
        cmd.header.frame_id = 'base_footprint'
        cmd.twist.linear.x = SPEED
        end = time.monotonic() + 120  # wall-clock cap: CI may run well under real time
        while (time.monotonic() < end
               and self.latest['/odom'].pose.pose.position.x - odom0.x < DISTANCE):
            cmd.header.stamp = self.node.get_clock().now().to_msg()
            self.nav.publish(cmd)
            rclpy.spin_once(self.node, timeout_sec=0.05)
        # commands stop: twist_mux / cmd_vel_timeout brake the wheels
        self.spin_until(lambda: abs(self.latest['/odom'].twist.twist.linear.x) < 0.01, 30)
        self.spin_until(lambda: False, 1.0)

        odom = self.latest['/odom'].pose.pose.position.x - odom0.x
        ekf = self.latest['/odometry/filtered'].pose.pose.position.x - ekf0.x
        truth1 = truth()
        gz_x, gz_y = truth1[0] - truth0[0], truth1[1] - truth0[1]
        msg = f'odom {odom:.3f} m, ekf {ekf:.3f} m, gz {gz_x:.3f} m (y {gz_y:.3f} m)'
        print(msg)
        self.assertGreater(odom, DISTANCE - 0.05, msg)
        self.assertAlmostEqual(ekf, odom, delta=0.05, msg=msg)
        self.assertAlmostEqual(gz_x, odom, delta=0.05, msg=msg)
        self.assertAlmostEqual(gz_y, 0.0, delta=0.05, msg=msg)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Processes exit cleanly."""

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -9, -15])
