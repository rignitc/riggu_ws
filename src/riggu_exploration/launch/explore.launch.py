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
Autonomous exploration: Nav2 with slam_toolbox, a map_saver server and the explorer.

Runs next to riggu_bringup (EKF, twist_mux, collision monitor). The explorer idles until
it is started: the pad (LB + Y held, armed only; riggu_teleop joy_generic.yaml) or
/explorer/start. It never arms; disarm or /estop stops it. When done it returns to its
start pose and saves the map + pose graph to map_dir (default $RIGGU_MAP_DIR or
~/riggu_maps).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Launch args that override explorer.yaml when set (non-empty).
OVERRIDES = {'max_radius': float, 'bounds_file': str, 'map_name': str, 'map_dir': str,
             'time_limit': float}


def overrides(context):
    """Explorer parameters from the launch args that are set."""
    params = {}
    for name, kind in OVERRIDES.items():
        value = LaunchConfiguration(name).perform(context)
        if value:
            params[name] = kind(value)
    return params


def explorer(context, use_sim_time):
    """Start the explorer: explorer.yaml, the pad's explorer section, launch overrides."""
    params = {'use_sim_time': use_sim_time, **overrides(context)}
    return [Node(package='riggu_exploration', executable='explorer', name='explorer',
                 output='screen',
                 parameters=[LaunchConfiguration('params_file'),
                             LaunchConfiguration('joy_config'), params])]


def generate_launch_description():
    """Build the launch description."""
    share = FindPackageShare('riggu_exploration')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'params_file', default_value=PathJoinSubstitution([share, 'config', 'explorer.yaml'])),
        DeclareLaunchArgument(
            'joy_config', default_value=PathJoinSubstitution(
                [FindPackageShare('riggu_teleop'), 'config', 'joy_generic.yaml']),
            description='Pad mapping (explorer toggle_buttons, toggle_hold)'),
        DeclareLaunchArgument(
            'nav_params_file', default_value=PathJoinSubstitution(
                [FindPackageShare('riggu_navigation'), 'config', 'nav2_params.yaml'])),
        DeclareLaunchArgument('max_radius', default_value='',
                              description='m from the start pose (0 = unbounded); '
                                          'default: explorer.yaml'),
        DeclareLaunchArgument('bounds_file', default_value='',
                              description='YAML polygon [[x, y], ...], map frame'),
        DeclareLaunchArgument('map_name', default_value='',
                              description='saved map name (default explore_<date>_<time>)'),
        DeclareLaunchArgument('map_dir', default_value='',
                              description='where to save (default $RIGGU_MAP_DIR or '
                                          '~/riggu_maps)'),
        DeclareLaunchArgument('time_limit', default_value='',
                              description='s from start; default: explorer.yaml'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open rviz/exploration.rviz (dev machine only)'),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('riggu_navigation'), 'launch', 'navigation.launch.py']),
            launch_arguments={'slam': 'true', 'use_sim_time': use_sim_time,
                              'params_file': LaunchConfiguration('nav_params_file')}.items()),
        # map_saver for the explorer's auto-save (same thresholds as scripts/save_map.sh)
        Node(package='nav2_map_server', executable='map_saver_server', name='map_saver',
             output='screen',
             parameters=[{'save_map_timeout': 10.0, 'free_thresh_default': 0.25,
                          'occupied_thresh_default': 0.65,
                          'map_subscribe_transient_local': True,
                          'bond_heartbeat_period': 0.0, 'use_sim_time': use_sim_time}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_exploration', output='screen',
             parameters=[{'node_names': ['map_saver'], 'autostart': True,
                          'bond_timeout': 0.0, 'use_sim_time': use_sim_time}]),
        OpaqueFunction(function=explorer, args=[use_sim_time]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'exploration.rviz'])],
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
