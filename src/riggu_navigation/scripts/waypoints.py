#!/usr/bin/env python3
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
Run a YAML list of poses through Nav2's waypoint_follower, once or looped.

    ros2 run riggu_navigation waypoints <file.yaml> [--loop] [--localizer slam_toolbox]

File format (see config/waypoints_house.yaml):

    frame_id: map          # optional, default map
    loop: false            # optional; --loop overrides
    poses:                 # [x, y, yaw] in metres / radians
      - [1.0, 0.5, 0.0]
      - [-4.5, 0.5, 3.14]

Waits for Nav2 to be active (and, with AMCL, for a pose estimate; it never sets one
itself), then sends the poses
to /follow_waypoints. Missed waypoints are reported, not fatal (stop_on_failure false).
Exit status: 0 when every waypoint of the last lap was reached, 1 otherwise.
Ctrl-C (or SIGTERM) cancels the run.
"""

import argparse
import math
import sys

import yaml


def load_waypoints(path):
    """Return (frame_id, loop, [(x, y, yaw), ...]) from a waypoint YAML file."""
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    poses = doc.get('poses') or []
    if not poses:
        raise ValueError(f'{path}: no poses')
    out = []
    for i, pose in enumerate(poses):
        if not isinstance(pose, (list, tuple)) or len(pose) != 3:
            raise ValueError(f'{path}: pose {i} is not [x, y, yaw]: {pose!r}')
        out.append(tuple(float(v) for v in pose))
    return str(doc.get('frame_id', 'map')), bool(doc.get('loop', False)), out


def quaternion_z_w(yaw):
    """(z, w) of a yaw-only quaternion."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def pose_stamped(frame_id, stamp, pose):
    """geometry_msgs/PoseStamped from (x, y, yaw)."""
    from geometry_msgs.msg import PoseStamped
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.pose.position.x, msg.pose.position.y = pose[0], pose[1]
    msg.pose.orientation.z, msg.pose.orientation.w = quaternion_z_w(pose[2])
    return msg


def parse_args(argv):
    """Command line (ROS args already removed)."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('file', help='waypoint YAML')
    parser.add_argument('--loop', action='store_true', help='repeat until Ctrl-C')
    parser.add_argument('--localizer', default='amcl',
                        help='lifecycle node to wait for (amcl, or slam_toolbox with slam:=true)')
    return parser.parse_args(argv)


def run_lap(nav, frame_id, poses):
    """Follow poses once; return missed waypoint indices, or None if the run failed."""
    from nav2_simple_commander.robot_navigator import TaskResult
    stamp = nav.get_clock().now().to_msg()
    if not nav.followWaypoints([pose_stamped(frame_id, stamp, p) for p in poses]):
        return None
    last = -1
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        if feedback and feedback.current_waypoint != last:
            last = feedback.current_waypoint
            nav.get_logger().info(f'waypoint {last + 1}/{len(poses)}')
    if nav.getResult() != TaskResult.SUCCEEDED:
        nav.get_logger().error(f'waypoint run ended: {nav.getResult()}')
        return None
    return [w.index for w in nav.result_future.result().result.missed_waypoints]


def wait_for_nav2(nav, localizer):
    """
    Wait for bt_navigator and the localiser to be active.

    With AMCL, also wait for a pose estimate (RViz "2D Pose Estimate"). BasicNavigator's
    own wait would publish a default initial pose at the map origin instead.
    """
    import rclpy
    if localizer != 'amcl':
        nav.waitUntilNav2Active(localizer=localizer)
        return
    nav.waitUntilNav2Active(localizer='robot_localization')  # skips its initial pose
    nav.get_logger().info('waiting for an AMCL pose (set one with 2D Pose Estimate)')
    while not nav.initial_pose_received:
        rclpy.spin_once(nav, timeout_sec=1.0)


def main(argv=None):
    """Entry point."""
    import rclpy
    from nav2_simple_commander.robot_navigator import BasicNavigator
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv if argv is None else argv)[1:])
    frame_id, loop, poses = load_waypoints(args.file)
    loop = loop or args.loop

    rclpy.init(args=argv)
    nav = BasicNavigator(node_name='waypoints')
    ok = False
    try:
        wait_for_nav2(nav, args.localizer)
        lap = 0
        while True:
            lap += 1
            nav.get_logger().info(f'lap {lap}: {len(poses)} waypoints in {frame_id}')
            missed = run_lap(nav, frame_id, poses)
            ok = missed == []
            if missed:
                nav.get_logger().warn(f'lap {lap}: missed waypoints {[m + 1 for m in missed]}')
            if missed is None or not loop:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            nav.cancelTask()
    finally:
        nav.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
