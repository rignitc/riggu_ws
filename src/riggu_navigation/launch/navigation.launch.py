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
Nav2 for riggu: localisation (or SLAM) plus planner, controller, behaviours, BT navigator.

slam:=false (default) includes localization.launch.py on map:= (required): AMCL waits for
an initial pose (RViz "2D Pose Estimate"). slam:=true includes slam.launch.py instead and
navigates while mapping; save the map with scripts/save_map.sh.

Runs next to riggu_bringup, which owns odom -> base_footprint (EKF) and the cmd_vel chain:
controller_server/behavior_server -> /cmd_vel_nav_raw -> velocity_smoother -> /cmd_vel_nav
-> twist_mux (joystick wins) -> collision_monitor -> diff_drive_controller.

Robot shape, lidar range and velocity/acceleration limits come from riggu_description
robot.yaml; nav2_params(context) merges them into a copy of params_file, which every node
loads (the costmaps are sub-nodes, so a per-node dict would not reach them).
"""

import copy
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from riggu_description import robot as robot_yaml
import yaml

LIFECYCLE_NODES = ['controller_server', 'smoother_server', 'planner_server',
                   'behavior_server', 'velocity_smoother', 'bt_navigator',
                   'waypoint_follower']
NAV_RAW = '/cmd_vel_nav_raw'   # controller + behaviours, before the velocity smoother
NAV_OUT = '/cmd_vel_nav'       # twist_mux nav input
# Lifecycle bonds off (here, in localization/slam.launch.py and riggu_bringup): every
# heartbeat (10 Hz per side) reached every bond, ~200 msg/s on /bond, which took the Pi from
# 22 % to 50 % CPU idle; a bond lost under load also shuts its whole group down. A dead node
# still stops the robot: its command stream ends and twist_mux / diff_drive_controller time
# out to zero. Nodes get NO_BOND, their lifecycle_manager bond_timeout 0.
NO_BOND = {'bond_heartbeat_period': 0.0}


def merge(base, overrides):
    """Deep-merge overrides into a copy of base."""
    out = copy.deepcopy(base)
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = value
    return out


def robot_overrides(robot):
    """Nav2 params derived from robot.yaml: footprint, lidar min range, limits."""
    def limit(key):
        return float(robot_yaml.value(robot, 'limits', key))
    v, w = limit('max_linear_velocity'), limit('max_angular_velocity')
    a, aw = limit('max_linear_accel'), limit('max_angular_accel')
    range_min = float(robot_yaml.value(robot, 'lidar', 'range_min'))
    footprint = robot_yaml.polygon_string(robot_yaml.footprint(robot))

    def costmap(name, layers):
        scan = {'obstacle_min_range': range_min, 'raytrace_min_range': range_min}
        params = {'footprint': footprint, **{layer: {'scan': scan} for layer in layers}}
        return {name: {'ros__parameters': params}}
    return {
        'local_costmap': costmap('local_costmap', ['obstacle_layer']),
        'global_costmap': costmap('global_costmap', ['obstacle_layer']),
        'controller_server': {'ros__parameters': {'FollowPath': {
            'vx_max': v, 'wz_max': w, 'ax_max': a, 'ax_min': -a, 'az_max': aw}}},
        'velocity_smoother': {'ros__parameters': {
            'max_velocity': [v, 0.0, w], 'min_velocity': [-v, 0.0, -w],
            'max_accel': [a, 0.0, aw], 'max_decel': [-a, 0.0, -aw]}},
    }


def nav2_params(context):
    """params_file with the robot.yaml overrides merged in (dict)."""
    with open(LaunchConfiguration('params_file').perform(context), encoding='utf-8') as f:
        params = yaml.safe_load(f)
    robot = robot_yaml.load(LaunchConfiguration('robot_config').perform(context))
    return merge(params, robot_overrides(robot))


def localisation(context, use_sim_time):
    """slam.launch.py (slam:=true) or localization.launch.py on map:=."""
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    share = FindPackageShare('riggu_navigation')
    args = {'use_sim_time': use_sim_time, 'robot_config': arg('robot_config')}
    if arg('slam') == 'true':
        name = 'slam.launch.py'
    else:
        if not arg('map'):
            raise RuntimeError('navigation.launch.py: map:=<saved map .yaml> is required '
                               'unless slam:=true')
        name = 'localization.launch.py'
        args.update(map=arg('map'), params_file=arg('params_file'))
    return [IncludeLaunchDescription(PathJoinSubstitution([share, 'launch', name]),
                                     launch_arguments=args.items())]


def navigation(context, use_sim_time):
    """Nav2 servers, velocity smoother and their lifecycle manager."""
    with tempfile.NamedTemporaryFile('w', prefix='riggu_nav2_', suffix='.yaml',
                                     delete=False) as f:
        yaml.safe_dump(nav2_params(context), f)
        params = [f.name, {'use_sim_time': use_sim_time, **NO_BOND}]

    def server(package, executable, remappings=()):
        return Node(package=package, executable=executable, name=executable,
                    output='screen', parameters=params, remappings=list(remappings))
    return [
        server('nav2_controller', 'controller_server', [('cmd_vel', NAV_RAW)]),
        server('nav2_smoother', 'smoother_server'),
        server('nav2_planner', 'planner_server'),
        server('nav2_behaviors', 'behavior_server', [('cmd_vel', NAV_RAW)]),
        server('nav2_bt_navigator', 'bt_navigator'),
        server('nav2_waypoint_follower', 'waypoint_follower'),
        server('nav2_velocity_smoother', 'velocity_smoother',
               [('cmd_vel', NAV_RAW), ('cmd_vel_smoothed', NAV_OUT)]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'node_names': LIFECYCLE_NODES, 'autostart': True, 'bond_timeout': 0.0,
                          'use_sim_time': use_sim_time}]),
    ]


def generate_launch_description():
    """Build the launch description."""
    share = FindPackageShare('riggu_navigation')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='',
                              description='Saved map .yaml (required unless slam:=true)'),
        DeclareLaunchArgument('slam', default_value='false', choices=['true', 'false'],
                              description='true: slam_toolbox instead of AMCL (map while '
                                          'navigating)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'params_file', default_value=PathJoinSubstitution(
                [share, 'config', 'nav2_params.yaml'])),
        DeclareLaunchArgument(
            'robot_config', default_value=PathJoinSubstitution(
                [FindPackageShare('riggu_description'), 'config', 'robot.yaml']),
            description='Dimensions file (footprint, lidar range, limits)'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open rviz/navigation.rviz (dev machine only)'),
        OpaqueFunction(function=localisation, args=[use_sim_time]),
        OpaqueFunction(function=navigation, args=[use_sim_time]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'navigation.rviz'])],
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
