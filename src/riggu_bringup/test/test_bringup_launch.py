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

"""bringup.launch.py: drive inactive on real, imu:=false, cmd_vel chain, monitor polygons, EKF."""

import importlib.util
from pathlib import Path

from xml.dom import minidom

from launch import LaunchContext
from launch.substitutions import TextSubstitution
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('bringup', PKG / 'launch' / 'bringup.launch.py')
bringup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bringup)
ROBOT_YAML = PKG.parent / 'riggu_description' / 'config' / 'robot.yaml'


def drive_args(mode):
    context = LaunchContext()
    context.launch_configurations.update({'mode': mode, 'robot_config': str(ROBOT_YAML)})
    (node,) = bringup.drive_spawner(context, 'controllers.yaml', 'false')
    return node._Node__arguments  # launch_ros keeps them private


@pytest.mark.parametrize('mode,inactive', [('real', True), ('sim', False), ('mock', False)])
def test_drive_spawner_inactive_only_on_real(mode, inactive):
    args = drive_args(mode)
    assert args[0] == 'diff_drive_controller'
    assert ('--inactive' in args) == inactive


def test_wheel_params_from_robot_yaml():
    args = ' '.join(drive_args('real'))
    assert '--controller-ros-args=-p wheel_radius:=' in args
    assert '--controller-ros-args=-r ~/cmd_vel:=/cmd_vel_safe' in args


def description(mode, imu):
    context = LaunchContext()
    context.launch_configurations.update({
        'mode': mode, 'imu': imu, 'robot_config': str(ROBOT_YAML),
        'drivelink_agent': 'tcp://127.0.0.1:47620', 'drivelink_device': 'base',
        'drivelink_token_file': '/etc/drivelink/token',
        'drivelink_left_label': 'pid_left', 'drivelink_right_label': 'pid_right'})
    return minidom.parseString(
        bringup.robot_description(context, TextSubstitution(text='controllers.yaml')))


def ros2_control_sensors(doc):
    return [s.getAttribute('name') for block in doc.getElementsByTagName('ros2_control')
            for s in block.getElementsByTagName('sensor')]


@pytest.mark.parametrize('mode', ['real', 'mock'])
def test_imu_optional(mode):
    with_imu, without = description(mode, 'true'), description(mode, 'false')
    assert ros2_control_sensors(with_imu) == ['imu']
    assert ros2_control_sensors(without) == []
    joints = [j.getAttribute('name') for b in without.getElementsByTagName('ros2_control')
              for j in b.getElementsByTagName('joint')]
    assert joints == ['left_wheel_joint', 'right_wheel_joint']
    # the imu_link frame stays in the model
    assert 'imu_link' in [link.getAttribute('name')
                          for link in without.getElementsByTagName('link')]


def test_real_maps_board_controller_labels():
    doc = description('real', 'false')
    instances = [p.firstChild.data for p in doc.getElementsByTagName('param')
                 if p.getAttribute('name') == 'instance']
    assert instances == ['pid_left', 'pid_right']


@pytest.mark.parametrize('imu,expected', [
    ('true', ['joint_state_broadcaster', 'imu_sensor_broadcaster']),
    ('false', ['joint_state_broadcaster'])])
def test_recover_never_arms(imu, expected):
    context = LaunchContext()
    context.launch_configurations.update({
        'mode': 'real', 'imu': imu, 'robot_config': str(ROBOT_YAML),
        'drivelink_agent': 'tcp://127.0.0.1:47620', 'drivelink_device': 'base',
        'drivelink_token_file': '/etc/drivelink/token',
        'drivelink_left_label': 'pid_left', 'drivelink_right_label': 'pid_right'})
    nodes = bringup.launch_setup(context, TextSubstitution(text='controllers.yaml'), 'false')
    (diagnostics,) = [n for n in nodes if n.node_executable == 'diagnostics']
    # launch_ros normalises keys to substitution tuples, list items to YAML substitutions
    params = {''.join(s.perform(context) for s in k): v
              for d in diagnostics._Node__parameters for k, v in d.items()}
    recovery = [yaml.safe_load(''.join(s.perform(context) for s in item))
                for item in params['recovery_controllers']]
    assert recovery == expected


MONITOR_YAML = PKG / 'config' / 'collision_monitor.yaml'


def polygons():
    config = yaml.safe_load(MONITOR_YAML.read_text())
    robot = yaml.safe_load(ROBOT_YAML.read_text())
    points = bringup.monitor_polygons(robot, config)
    return ({k: yaml.safe_load(v) for k, v in points.items()},
            config['riggu_footprint']['ros__parameters'], robot)


def extent(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return max(xs), min(xs), max(ys), min(ys)


def test_monitor_polygons_cover_every_sub_polygon():
    """Every velocity sub-polygon in the yaml gets points from the launch, and no more."""
    p = yaml.safe_load(MONITOR_YAML.read_text())['collision_monitor']['ros__parameters']
    assert p['polygons'] == ['Stop', 'Slowdown']
    assert 'FootprintApproach' not in p
    expected = set()
    for name in p['polygons']:
        assert p[name]['type'] == 'velocity_polygon' and not p[name]['holonomic']
        assert 'points' not in p[name]
        expected |= {f'{name}.{sub}.points' for sub in p[name]['velocity_polygons']}
    assert set(polygons()[0]) == expected


def test_monitor_bins_cover_every_command():
    """The turn bin comes first (its range holds 0); the bins tile -10..10 m/s, no gap."""
    p = yaml.safe_load(MONITOR_YAML.read_text())['collision_monitor']['ros__parameters']
    for name in p['polygons']:
        subs = p[name]['velocity_polygons']
        assert subs[0] == 'turn'
        assert p[name]['turn']['linear_min'] < 0 < p[name]['turn']['linear_max'] <= 0.05
        ranges = sorted((p[name][s]['linear_min'], p[name][s]['linear_max']) for s in subs[1:])
        assert ranges[0][0] <= -1.0 and ranges[-1][1] >= 1.0
        for (_, high), (low, _) in zip(ranges, ranges[1:]):
            assert low <= high
        for sub in subs:
            assert p[name][sub]['theta_min'] <= -2.0 and p[name][sub]['theta_max'] >= 2.0


def test_monitor_stop_zone_is_the_stopping_distance():
    """Stop grows toward travel by v*latency + v^2/2a at the bin's top speed; turn doesn't."""
    points, grow, robot = polygons()
    vmax = robot['limits']['max_linear_velocity']['value']
    decel = robot['limits']['max_linear_accel']['value']
    turn = extent(points['Stop.turn.points'])
    for sub, speed in (('forward_slow', 0.15), ('forward_mid', 0.30), ('forward_fast', vmax)):
        fwd = extent(points[f'Stop.{sub}.points'])
        reach = speed * grow['latency'] + speed ** 2 / (2 * decel)
        assert fwd[0] == pytest.approx(turn[0] + reach, abs=1e-4)
        assert fwd[1:] == pytest.approx(turn[1:], abs=1e-4)  # nothing behind or aside
        back = extent(points[f'Stop.{sub.replace("forward", "backward")}.points'])
        assert back[1] == pytest.approx(turn[1] - reach, abs=1e-4)
        assert back[0] == pytest.approx(turn[0], abs=1e-4)
    # full speed (0.5 m/s): the zone a sudden obstacle needs (Phase 8 sim)
    assert extent(points['Stop.forward_fast.points'])[0] - turn[0] >= 0.2


def test_monitor_slowdown_reaches_past_stop():
    points, grow, _ = polygons()
    for sub in ('forward_slow', 'forward_mid', 'forward_fast'):
        stop, slow = extent(points[f'Stop.{sub}.points']), extent(points[f'Slowdown.{sub}.points'])
        assert slow[0] == pytest.approx(stop[0] + grow['slowdown_ahead'], abs=1e-4)
        assert slow[2] == pytest.approx(stop[2] + grow['slowdown_side'], abs=1e-4)
    turn = extent(points['Slowdown.turn.points'])
    assert turn[0] - extent(points['Stop.turn.points'])[0] == pytest.approx(
        grow['slowdown_side'], abs=1e-4)


def chain(mode, check_joy, joy='auto', arm='auto'):
    """Return the teleop include args and collision_monitor params for these args."""
    context = LaunchContext()
    context.launch_configurations.update({
        'mode': mode, 'joy': joy, 'arm': arm, 'collision_check_joy': check_joy,
        'robot_config': str(ROBOT_YAML),
        'collision_monitor_config': str(PKG / 'config' / 'collision_monitor.yaml')})
    teleop, monitor, _ = bringup.cmd_vel_chain(context, 'false')

    def text(subs):
        return subs if isinstance(subs, str) else ''.join(s.perform(context) for s in subs)
    include = {text(k): text(v) for k, v in teleop.launch_arguments}
    # launch_ros keeps values as YAML-encoded substitutions
    params = {text(k): v if isinstance(v, float) else yaml.safe_load(text(v))
              for d in monitor._Node__parameters if isinstance(d, dict) for k, v in d.items()}
    return include, params


@pytest.mark.parametrize('mode,pad', [('real', 'true'), ('sim', 'false'), ('mock', 'false')])
def test_chain_through_collision_monitor(mode, pad):
    include, params = chain(mode, 'true')
    assert include['cmd_vel_out'] == '/cmd_vel_mux' and include['nav_in'] == '/cmd_vel_nav'
    assert include['joy'] == pad and include['arm'] == pad
    assert params['cmd_vel_in_topic'] == '/cmd_vel_mux'
    assert params['cmd_vel_out_topic'] == '/cmd_vel_safe'
    assert ('scan.source_timeout' in params) == (mode == 'mock')
    assert 'Stop.forward_fast.points' in params and 'Slowdown.turn.points' in params


def test_collision_monitor_has_no_bond():
    """A bond lost under CPU load shut the monitor down; it runs without one."""
    config = yaml.safe_load((PKG / 'config' / 'collision_monitor.yaml').read_text())
    assert config['collision_monitor']['ros__parameters']['bond_heartbeat_period'] == 0.0
    text = (PKG / 'launch' / 'bringup.launch.py').read_text()
    assert "'node_names': ['collision_monitor'], 'autostart': True,\n" \
           "                          'bond_timeout': 0.0," in text


def test_joy_bypass_moves_monitor_to_nav():
    include, params = chain('real', 'false', joy='false', arm='false')
    assert include['cmd_vel_out'] == '/cmd_vel_safe'
    assert include['nav_in'] == '/cmd_vel_nav_checked'
    assert include['joy'] == 'false' and include['arm'] == 'false'
    assert params['cmd_vel_in_topic'] == '/cmd_vel_nav'
    assert params['cmd_vel_out_topic'] == '/cmd_vel_nav_checked'


def ekf(imu='true', orientation='true'):  # orientation: the non-default variant
    context = LaunchContext()
    context.launch_configurations.update({
        'imu': imu, 'use_imu_orientation': orientation,
        'ekf_config': str(PKG / 'config' / 'ekf.yaml'),
        'ekf_gyro_only_config': str(PKG / 'config' / 'ekf_gyro_only.yaml')})
    return bringup.ekf_params(context)


YAW, VX, VY, VYAW = 5, 6, 7, 11


def test_ekf_fuses_wheels_and_imu():
    params = ekf()
    assert params['two_d_mode'] and params['frequency'] == 30.0
    assert (params['world_frame'], params['base_link_frame']) == ('odom', 'base_footprint')
    assert params['twist0'] == '/wheel/twist' and params['imu0'] == '/imu/corrected'
    assert not [k for k in params if k.startswith('odom0')]  # /odom stops while disarmed
    assert [i for i, on in enumerate(params['twist0_config']) if on] == [VX, VY, VYAW]
    assert [i for i, on in enumerate(params['imu0_config']) if on] == [YAW, VYAW]


def test_ekf_gyro_only_drops_absolute_yaw():
    params = ekf(orientation='false')
    assert [i for i, on in enumerate(params['imu0_config']) if on] == [VYAW]
    assert params['twist0_config'] == ekf()['twist0_config']


def test_ekf_without_imu_uses_wheels_only():
    params = ekf(imu='false')
    assert not [k for k in params if k.startswith('imu0')]
    assert params['twist0'] == '/wheel/twist'


def test_only_the_ekf_publishes_odom_tf():
    controllers = yaml.safe_load((PKG / 'config' / 'controllers.yaml').read_text())
    assert controllers['diff_drive_controller']['ros__parameters']['enable_odom_tf'] is False
    assert ekf()['publish_tf'] is True


@pytest.mark.parametrize('mode,expected', [('sim', 1.0), ('mock', 1.0)])
def test_gyro_scale_only_on_real(mode, expected):
    context = LaunchContext()
    context.launch_configurations.update({'mode': mode, 'robot_config': str(ROBOT_YAML)})
    assert bringup.gyro_z_scale(context) == expected


def test_gyro_scale_real_from_robot_yaml():
    context = LaunchContext()
    context.launch_configurations.update({'mode': 'real', 'robot_config': str(ROBOT_YAML)})
    robot = yaml.safe_load(ROBOT_YAML.read_text())
    assert bringup.gyro_z_scale(context) == robot['imu']['gyro_z_scale']['value'] != 1.0


def test_default_is_gyro_only():
    launch = (PKG / 'launch' / 'bringup.launch.py').read_text()
    assert "DeclareLaunchArgument('use_imu_orientation', default_value='false'" in launch
