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

"""Static checks: slam_toolbox / AMCL / Nav2 config, launch wiring, sim reference map."""

import importlib.util
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
ROBOT_YAML = Path(get_package_share_directory('riggu_description')) / 'config' / 'robot.yaml'


def load(path):
    """Read a yaml file."""
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def launch_module(name):
    """Import a launch file from this package's source tree."""
    spec = importlib.util.spec_from_file_location(name, PKG / 'launch' / f'{name}.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def robot():
    """riggu_description robot.yaml."""
    return load(ROBOT_YAML)


def test_slam_toolbox_params():
    """REP-105 frames, /scan, 5 cm cells; laser range left to the launch."""
    p = load(PKG / 'config' / 'slam_toolbox.yaml')['slam_toolbox']['ros__parameters']
    assert (p['map_frame'], p['odom_frame'], p['base_frame']) == ('map', 'odom',
                                                                  'base_footprint')
    assert p['scan_topic'] == '/scan'
    assert p['mode'] == 'mapping'
    assert p['resolution'] == pytest.approx(0.05)
    assert 'min_laser_range' not in p and 'max_laser_range' not in p


def test_amcl_params():
    """Diff-drive motion model, REP-105 frames; laser range and map left to the launch."""
    params = load(PKG / 'config' / 'nav2_params.yaml')
    p = params['amcl']['ros__parameters']
    assert p['robot_model_type'] == 'nav2_amcl::DifferentialMotionModel'
    assert (p['global_frame_id'], p['odom_frame_id'], p['base_frame_id']) == (
        'map', 'odom', 'base_footprint')
    assert p['tf_broadcast'] is True
    assert 'laser_min_range' not in p and 'laser_max_range' not in p
    assert params['map_server']['ros__parameters']['yaml_filename'] == ''


@pytest.mark.parametrize('name', ['slam', 'localization'])
def test_launch_lidar_range(name, robot):
    """Both launches take the laser range from robot.yaml (C1: 0.05-12 m)."""
    context = LaunchContext()
    context.launch_configurations['robot_config'] = str(ROBOT_YAML)
    assert launch_module(name).lidar_range(context) == (
        robot['lidar']['range_min']['value'], robot['lidar']['range_max']['value'])


def test_sim_reference_map():
    """maps/house.yaml: 5 cm, trinary, image next to it, covers the 10 x 8 m house."""
    meta = load(PKG / 'maps' / 'house.yaml')
    assert meta['resolution'] == pytest.approx(0.05)
    image = PKG / 'maps' / meta['image']
    assert image.is_file()
    with open(image, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        width, height = (int(v) for v in line.split())
    assert width * meta['resolution'] >= 10.0
    assert height * meta['resolution'] >= 8.0


@pytest.fixture
def nav2():
    """navigation.launch.py's merged Nav2 params (nav2_params.yaml + robot.yaml)."""
    context = LaunchContext()
    context.launch_configurations.update({
        'params_file': str(PKG / 'config' / 'nav2_params.yaml'),
        'robot_config': str(ROBOT_YAML)})
    return launch_module('navigation').nav2_params(context)


def ros(params, *path):
    """params[path...]['ros__parameters']."""
    for key in path:
        params = params[key]
    return params['ros__parameters']


def test_nav2_plugins(nav2):
    """Smac 2D planner, MPPI DiffDrive controller, default BTs, stamped twists."""
    assert ros(nav2, 'planner_server')['GridBased']['plugin'] == \
        'nav2_smac_planner::SmacPlanner2D'
    follow = ros(nav2, 'controller_server')['FollowPath']
    assert follow['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert follow['motion_model'] == 'DiffDrive'
    assert ros(nav2, 'controller_server')['controller_frequency'] == pytest.approx(20.0)
    assert follow['model_dt'] == pytest.approx(1.0 / 20.0)
    assert follow['batch_size'] <= 1000  # Pi 5
    bt = ros(nav2, 'bt_navigator')
    assert 'default_nav_to_pose_bt_xml' not in bt  # Nav2 default BT with recoveries
    for node in ('controller_server', 'behavior_server', 'velocity_smoother'):
        assert ros(nav2, node)['enable_stamped_cmd_vel'] is True


def test_nav2_frames(nav2):
    """REP-105: map/odom, base_footprint everywhere; odometry from the EKF."""
    assert ros(nav2, 'global_costmap', 'global_costmap')['global_frame'] == 'map'
    assert ros(nav2, 'local_costmap', 'local_costmap')['global_frame'] == 'odom'
    for path in (('global_costmap', 'global_costmap'), ('local_costmap', 'local_costmap'),
                 ('bt_navigator',), ('behavior_server',)):
        assert ros(nav2, *path)['robot_base_frame'] == 'base_footprint'
    for node in ('bt_navigator', 'controller_server', 'velocity_smoother'):
        assert ros(nav2, node)['odom_topic'] == '/odometry/filtered'


def test_nav2_limits_from_robot_yaml(nav2, robot):
    """MPPI and the velocity smoother take speed/accel limits from robot.yaml."""
    lim = {k: v['value'] for k, v in robot['limits'].items()}
    follow = ros(nav2, 'controller_server')['FollowPath']
    assert follow['vx_max'] == lim['max_linear_velocity']
    assert follow['wz_max'] == lim['max_angular_velocity']
    assert follow['ax_max'] == lim['max_linear_accel'] == -follow['ax_min']
    assert follow['az_max'] == lim['max_angular_accel']
    assert -lim['max_linear_velocity'] <= follow['vx_min'] < 0
    smoother = ros(nav2, 'velocity_smoother')
    assert smoother['max_velocity'] == [lim['max_linear_velocity'], 0.0,
                                        lim['max_angular_velocity']]
    assert smoother['min_velocity'] == [-v for v in smoother['max_velocity']]
    assert smoother['max_accel'] == [lim['max_linear_accel'], 0.0, lim['max_angular_accel']]
    assert smoother['max_decel'] == [-a for a in smoother['max_accel']]
    raw = load(PKG / 'config' / 'nav2_params.yaml')  # not repeated in the yaml
    assert 'vx_max' not in raw['controller_server']['ros__parameters']['FollowPath']
    assert 'max_velocity' not in raw['velocity_smoother']['ros__parameters']


def test_nav2_costmaps(nav2, robot):
    """Footprint from robot.yaml, scan min range from the C1, inflation > circumradius."""
    from riggu_description import robot as robot_yaml
    poly = robot_yaml.footprint(robot)
    circumradius = max(math.hypot(x, y) for x, y in poly)
    range_min, range_max = (robot['lidar'][k]['value'] for k in ('range_min', 'range_max'))
    raw = load(PKG / 'config' / 'nav2_params.yaml')
    for name in ('local_costmap', 'global_costmap'):
        p = ros(nav2, name, name)
        flat = [v for point in yaml.safe_load(p['footprint']) for v in point]
        assert flat == pytest.approx([v for point in poly for v in point], abs=1e-4)
        assert 'footprint' not in raw[name][name]['ros__parameters']
        assert 'robot_radius' not in p
        scan = p['obstacle_layer']['scan']
        assert scan['topic'] == '/scan'
        assert scan['obstacle_min_range'] == scan['raytrace_min_range'] == range_min
        assert scan['obstacle_max_range'] <= scan['raytrace_max_range'] <= range_max
        assert p['inflation_layer']['inflation_radius'] > circumradius
    assert ros(nav2, 'global_costmap', 'global_costmap')['plugins'][0] == 'static_layer'


def test_navigation_launch_remaps_into_twist_mux():
    """controller/behaviours -> smoother -> /cmd_vel_nav; nothing reaches /cmd_vel_safe."""
    nav = launch_module('navigation')
    assert nav.NAV_OUT == '/cmd_vel_nav'
    text = (PKG / 'launch' / 'navigation.launch.py').read_text()
    assert "/cmd_vel_safe'" not in text
    assert "('cmd_vel_smoothed', NAV_OUT)" in text
    assert 'collision_monitor' not in nav.LIFECYCLE_NODES  # riggu_bringup owns it


def test_navigation_requires_map_without_slam():
    """slam:=false and no map:= fails at launch."""
    context = LaunchContext()
    context.launch_configurations.update({'slam': 'false', 'map': '',
                                          'robot_config': str(ROBOT_YAML),
                                          'params_file': 'x.yaml'})
    with pytest.raises(RuntimeError, match='map:='):
        launch_module('navigation').localisation(context, 'false')


@pytest.mark.parametrize('name', ['navigation', 'localization', 'slam'])
def test_lifecycle_managers_have_no_bond(name):
    """/bond heartbeats cost the Pi ~30 % CPU; every manager here runs without bonds."""
    text = (PKG / 'launch' / f'{name}.launch.py').read_text()
    assert text.count("'autostart': True") == text.count("'bond_timeout': 0.0") == 1


def test_lifecycle_nodes_send_no_bond_heartbeat(nav2):
    assert launch_module('navigation').NO_BOND == {'bond_heartbeat_period': 0.0}
    assert '**NO_BOND}' in (PKG / 'launch' / 'navigation.launch.py').read_text()
    text = (PKG / 'launch' / 'localization.launch.py').read_text()
    assert text.count("'bond_heartbeat_period': 0.0") == 2  # map_server, amcl
    # A `/**` block here would put the launches' `/**` overrides (map path) first, and lose.
    assert '/**' not in nav2


def test_merge_is_deep():
    nav = launch_module('navigation')
    base = {'a': {'b': 1, 'c': {'d': 2}}, 'e': 3}
    out = nav.merge(base, {'a': {'c': {'f': 4}}, 'e': 5})
    assert out == {'a': {'b': 1, 'c': {'d': 2, 'f': 4}}, 'e': 5}
    assert base['a']['c'] == {'d': 2}
