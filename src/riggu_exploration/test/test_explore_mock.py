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
explore.launch.py on bringup mode:=mock in the sim house.

The mock robot's odometry is exact and starts at the reference map's origin (the sim
spawn), so odom -> laser is its true pose: the test raycasts /scan from it on
riggu_navigation maps/house.yaml. The pad combo starts exploration and a disarm stops it;
then ~/start runs it to the end inside a bounds polygon (the spawn room, so CI stays short;
the whole house is checked in Gazebo): the explorer must map the room, come back to the
start and save the map and pose graph.
"""

import math
import os
import shutil
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import SwitchController
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
from lifecycle_msgs.srv import GetState
import numpy as np
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
import tf2_ros
import yaml

MAP_YAML = os.path.join(get_package_share_directory('riggu_navigation'), 'maps', 'house.yaml')
JOY_YAML = os.path.join(get_package_share_directory('riggu_teleop'), 'config',
                        'joy_generic.yaml')
# fixed: launch_testing imports this file more than once
MAP_DIR = os.path.join(tempfile.gettempdir(), f'riggu_explore_mock_{os.getuid()}')
TIME_LIMIT = 300.0      # s: the explorer gives up (returns and saves) after this
# Spawn room (house.sdf x 0..5, y -4..1, walls 0.1 m) in the map frame (origin = spawn,
# world 2.5 -1.5): the bounds polygon, and where coverage is measured.
ROOM = [[-2.45, -2.45], [2.45, -2.45], [2.45, 2.45], [-2.45, 2.45]]
BOUNDS = os.path.join(MAP_DIR, 'room.yaml')
BEAMS = 400             # C1 in sim: 0.72 deg; sparser beams leave unknown gaps far out
RANGE_MAX = 8.0
COVERAGE = 0.90         # of the reference map's free cells in ROOM, free in the saved map
HOME_TOLERANCE = 0.3    # m
HEADING_TOLERANCE = 0.4  # rad: nav2 yaw_goal_tolerance 0.25 + slack


def read_pgm(yaml_path):
    """(meta, width, height, rows bottom-up of pixel values) of a map_server map."""
    with open(yaml_path, encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    with open(os.path.join(os.path.dirname(yaml_path), meta['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        width, height = (int(v) for v in line.split())
        f.readline()
        pixels = f.read()
    rows = [pixels[(height - 1 - j) * width:(height - j) * width] for j in range(height)]
    return meta, width, height, rows


class Grid:
    """Occupancy of a map_server map, for raycasting and coverage."""

    def __init__(self, path):
        meta, self.width, self.height, rows = read_pgm(path)
        below = (1.0 - meta['occupied_thresh']) * 255
        above = (1.0 - meta['free_thresh']) * 255
        self.occupied = np.array([[v < below for v in row] for row in rows])
        self.free = [[v > above for v in row] for row in rows]
        self.res, self.origin = meta['resolution'], meta['origin']

    def free_at(self, x, y):
        i = int((x - self.origin[0]) / self.res)
        j = int((y - self.origin[1]) / self.res)
        return 0 <= i < self.width and 0 <= j < self.height and self.free[j][i]

    def free_cells(self, x0, y0, x1, y1):
        """Centres of the free cells inside the rectangle (x0, y0)-(x1, y1)."""
        cells = [(self.origin[0] + (i + 0.5) * self.res, self.origin[1] + (j + 0.5) * self.res)
                 for j in range(self.height) for i in range(self.width) if self.free[j][i]]
        return [(x, y) for x, y in cells if x0 <= x <= x1 and y0 <= y <= y1]

    def raycast(self, x, y, yaw):
        """BEAMS ranges (angle_min -pi) from (x, y, yaw) to the first occupied cell."""
        angles = yaw - math.pi + np.arange(BEAMS) * 2 * math.pi / BEAMS
        dist = np.arange(1, int(RANGE_MAX / self.res)) * self.res
        i = np.floor((x - self.origin[0] + np.outer(np.cos(angles), dist)) / self.res)
        j = np.floor((y - self.origin[1] + np.outer(np.sin(angles), dist)) / self.res)
        inside = (i >= 0) & (j >= 0) & (i < self.width) & (j < self.height)
        hit = np.zeros(i.shape, dtype=bool)
        hit[inside] = self.occupied[j[inside].astype(int), i[inside].astype(int)]
        first = np.argmax(hit, axis=1)
        return [float(dist[k]) if hit[b, k] else math.inf for b, k in enumerate(first)]


@pytest.mark.launch_test
def generate_test_description():
    """Mock bring-up plus explore.launch.py."""
    def include(pkg, name, args):
        return IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare(pkg), 'launch', name]),
            launch_arguments=args.items())
    shutil.rmtree(MAP_DIR, ignore_errors=True)
    os.makedirs(MAP_DIR)
    with open(BOUNDS, 'w', encoding='utf-8') as f:
        yaml.safe_dump({'polygon': ROOM}, f)
    return LaunchDescription([
        # imu:=false: the mock IMU reads a constant zero yaw rate, which the EKF would
        # fuse against the wheels and the robot could not turn in odom
        include('riggu_bringup', 'bringup.launch.py', {'mode': 'mock', 'imu': 'false'}),
        include('riggu_exploration', 'explore.launch.py',
                {'map_dir': MAP_DIR, 'map_name': 'room_explored', 'bounds_file': BOUNDS,
                 'time_limit': str(TIME_LIMIT)}),
        launch_testing.actions.ReadyToTest(),
    ])


def yaw_of(q):
    """Yaw of a geometry_msgs Quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TestExploreMock(unittest.TestCase):
    """Pad start, disarm stop, then a full exploration of the spawn room."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_explore_mock')
        cls.grid = Grid(MAP_YAML)
        cls.tf = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf, cls.node)
        cls.scan_pub = cls.node.create_publisher(LaserScan, '/scan', 10)
        cls.joy_pub = cls.node.create_publisher(Joy, '/joy', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        cls.state, cls.saved, cls.states = None, None, []
        cls.node.create_subscription(String, '/explorer/state', cls.on_state, latched)
        cls.node.create_subscription(
            String, '/explorer/saved_map', lambda m: setattr(cls, 'saved', m.data), latched)
        cls.node.create_timer(0.1, cls.publish_scan)
        with open(JOY_YAML, encoding='utf-8') as f:
            cls.pad = yaml.safe_load(f)['explorer']['ros__parameters']

    @classmethod
    def on_state(cls, msg):
        cls.state = msg.data
        cls.states.append(msg.data)

    @classmethod
    def laser_pose(cls):
        """(x, y, yaw) of the laser in odom (= the reference map: exact mock odometry)."""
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

    def call(self, srv_type, name, request, timeout=10.0):
        client = self.node.create_client(srv_type, name)
        self.assertTrue(client.wait_for_service(timeout_sec=timeout), f'no {name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertIsNotNone(future.result(), f'{name} timed out')
        return future.result()

    def hold_pad_combo(self):
        """Hold the explorer toggle buttons for toggle_hold + 0.5 s at 20 Hz."""
        buttons = self.pad['toggle_buttons']
        msg = Joy()
        msg.axes = [0.0] * 8
        msg.buttons = [1 if b in buttons else 0 for b in range(max(buttons) + 1)]
        end = time.monotonic() + self.pad['toggle_hold'] + 0.5
        while time.monotonic() < end:
            msg.header.stamp = self.node.get_clock().now().to_msg()
            self.joy_pub.publish(msg)
            self.spin_until(lambda: False, 0.05)
        msg.buttons = [0] * len(msg.buttons)
        self.joy_pub.publish(msg)

    def switch(self, activate):
        req = SwitchController.Request()
        names = ['diff_drive_controller']
        req.activate_controllers, req.deactivate_controllers = (
            (names, []) if activate else ([], names))
        req.strictness = SwitchController.Request.STRICT
        self.assertTrue(self.call(SwitchController, '/controller_manager/switch_controller',
                                  req).ok)

    def base_pose(self):
        """(x, y, yaw) of base_footprint in odom."""
        t = self.tf.lookup_transform('odom', 'base_footprint', Time())
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def test_explore_room(self):
        self.assertTrue(self.spin_until(lambda: self.laser_pose() is not None, 60.0))
        self.wait_active('bt_navigator', 120.0)
        self.wait_active('map_saver', 30.0)
        self.assertTrue(self.spin_until(lambda: self.state == 'idle', 30.0), self.state)
        self.spin_until(lambda: False, 3.0)  # /map, costmap and the armed poll

        # the pad combo starts it, a disarm stops it
        self.hold_pad_combo()
        self.assertTrue(self.spin_until(lambda: self.state == 'exploring', 5.0),
                        f'pad combo did not start exploring ({self.state})')
        self.switch(activate=False)
        self.assertTrue(self.spin_until(lambda: self.state == 'idle', 5.0),
                        f'disarm did not stop exploring ({self.state})')
        # disarmed: the pad combo is ignored, ~/start refused
        self.spin_until(lambda: False, 1.0)
        self.hold_pad_combo()
        self.spin_until(lambda: False, 1.0)
        self.assertEqual(self.state, 'idle')
        self.assertFalse(self.call(Trigger, '/explorer/start', Trigger.Request()).success)
        self.switch(activate=True)

        # a full run from ~/start (the armed poll runs at 2 Hz)
        start_yaw = self.base_pose()[2]
        self.assertTrue(self.spin_until(
            lambda: self.call(Trigger, '/explorer/start', Trigger.Request()).success, 10.0),
            'explorer/start refused while armed')
        start = time.monotonic()
        self.assertTrue(self.spin_until(lambda: self.state == 'done', TIME_LIMIT + 240.0),
                        f'not done ({self.state})')
        elapsed = time.monotonic() - start
        self.assertIn('returning', self.states)

        x, y, yaw = self.base_pose()
        self.assertLess(math.hypot(x, y), HOME_TOLERANCE, f'ended at {x:.2f} {y:.2f}')
        heading = abs(math.remainder(yaw - start_yaw, 2 * math.pi))
        self.assertLess(heading, HEADING_TOLERANCE,
                        f'ended facing {yaw:.2f} rad, started facing {start_yaw:.2f}')

        base = os.path.join(MAP_DIR, 'room_explored')
        self.assertTrue(self.spin_until(lambda: self.saved is not None, 5.0), 'no saved_map')
        self.assertEqual(self.saved, base)
        for ext in ('.yaml', '.pgm', '.posegraph', '.data'):
            self.assertTrue(os.path.exists(base + ext), f'no {base}{ext}')
        saved = Grid(base + '.yaml')
        reference = self.grid.free_cells(*ROOM[0], *ROOM[2])
        covered = sum(saved.free_at(cx, cy) for cx, cy in reference) / len(reference)
        print(f'explored in {elapsed:.0f} s, coverage {covered:.1%}, home error '
              f'{math.hypot(x, y):.2f} m, heading error {heading:.2f} rad')
        self.assertGreaterEqual(covered, COVERAGE)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Every process exits cleanly."""

    def test_exit_codes(self, proc_info):
        for name in proc_info.process_names():
            allowed = [0, -2, -15]
            if 'slam_toolbox' in name:
                # Jazzy slam_toolbox 2.8 aborts in teardown on SIGINT (see riggu_navigation)
                allowed.append(-6)
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=allowed, process=name)
