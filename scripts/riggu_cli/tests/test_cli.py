"""riggu CLI without ROS or Docker: parsing, context detection, profiles, helpers."""

from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from riggu_cli import build, context, dev, main, robot, sim, util  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]


def parse(*argv):
    parser, _ = main.build_parser()
    return parser.parse_args(list(argv))


# --- parsing and dispatch targets ---------------------------------------------------

@pytest.mark.parametrize('argv, func, where', [
    (['build'], build.build, main.ROS),
    (['build', 'riggu_teleop'], build.build, main.ROS),
    (['test', '--sim'], build.test, main.ROS),
    (['lint', '--staged'], build.lint, main.ROS),
    (['ci'], build.ci, main.ROS),
    (['hooks', 'install'], build.hooks_install, main.HOST),
    (['clean', '-y'], build.clean, main.HOST),
    (['sim', '--headless'], sim.sim, main.ROS),
    (['nav', '--map', 'house'], sim.nav, main.ROS),
    (['teleop'], sim.teleop, main.ROS),
    (['explore'], sim.explore, main.ROS),
    (['explore', 'start'], sim.explore, main.ROS),
    (['robot', 'explore', '--max-radius', '3'], robot.explore, main.HOST),
    (['map', 'save', 'room'], sim.map_save, main.ROS),
    (['robot', 'status'], robot.status, main.HOST),
    (['robot', 'rviz', '--offline'], robot.rviz, main.ROS),
    (['robot', 'nav', '--map', 'room1'], robot.nav, main.HOST),
    (['robot', 'map', 'fetch', 'room1'], robot.map_fetch, main.HOST),
    (['new', 'demo_pkg', '--python'], dev.new, main.HOST),
    (['pr', '--draft'], dev.pr, main.HOST),
])
def test_commands_parse_to_handler_and_place(argv, func, where):
    args = parse(*argv)
    assert args.func is func
    assert args.where == where


def test_ci_runs_fresh_and_headless():
    args = parse('ci')
    assert args.fresh and args.docker_args == build.HEADLESS


def test_robot_nav_needs_map():
    with pytest.raises(SystemExit):
        parse('robot', 'nav')


def test_listing_names_every_group():
    _, listing = main.build_parser()
    text = main.listing_text(listing, 'host')
    for title, _ in main.GROUPS:
        assert title in text
    assert 'teleop' in text and '_complete' not in text


def test_no_arguments_prints_listing(capsys):
    assert main.main([]) == 0
    assert 'Build and test' in capsys.readouterr().out


def test_completion_candidates():
    parser, _ = main.build_parser()
    assert 'build' in main._candidates(parser, [])
    assert '_complete' not in main._candidates(parser, [])
    assert 'riggu_teleop' in main._candidates(parser, ['build'])
    assert 'status' in main._candidates(parser, ['robot'])
    assert 'house' in main._candidates(parser, ['nav', '--map'])


# --- context ------------------------------------------------------------------------

def fake_root(tmp_path, *paths):
    for rel in paths:
        target = tmp_path / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        target.touch()
    return tmp_path


def test_detect_container_by_env_and_dockerenv(tmp_path):
    assert context.detect({'RIGGU_CONTAINER': '1'}, tmp_path) == 'container'
    assert context.detect({}, fake_root(tmp_path, '.dockerenv')) == 'container'


def test_detect_host_without_jazzy(tmp_path):
    # The dev host: Lyrical only.
    assert context.detect({}, fake_root(tmp_path, 'opt/ros/lyrical/setup.bash')) == 'host'


def test_detect_native_and_robot(tmp_path, monkeypatch):
    root = fake_root(tmp_path, 'opt/ros/jazzy/setup.bash')
    monkeypatch.setattr(context.platform, 'machine', lambda: 'x86_64')
    assert context.detect({}, root) == 'native'
    fake_root(tmp_path, 'etc/systemd/system/riggu-base.service')
    assert context.detect({}, root) == 'native'      # not the Pi without aarch64
    monkeypatch.setattr(context.platform, 'machine', lambda: 'aarch64')
    assert context.detect({}, root) == 'robot'


def test_detect_override(tmp_path):
    assert context.detect({'RIGGU_CONTEXT': 'robot'}, tmp_path) == 'robot'
    with pytest.raises(SystemExit):
        context.detect({'RIGGU_CONTEXT': 'moon'}, tmp_path)


def test_default_profiles():
    assert context.DEFAULT_PROFILE == {'container': 'sim', 'native': 'sim', 'robot': 'robot'}


def test_foreign_ros_and_clean_env():
    assert context.foreign_ros({'ROS_DISTRO': 'lyrical'}) == 'lyrical'
    assert context.foreign_ros({'ROS_DISTRO': 'jazzy'}) == ''
    assert context.foreign_ros({}) == ''
    env = context.ros_env({'ROS_DISTRO': 'lyrical', 'AMENT_PREFIX_PATH': '/opt/ros/lyrical',
                           'PYTHONPATH': 'x', 'HOME': '/home/u'})
    assert env == {'HOME': '/home/u'}


def test_lyrical_refused_where_ros_runs_directly(monkeypatch):
    monkeypatch.setenv('ROS_DISTRO', 'lyrical')
    with pytest.raises(util.Fail, match='lyrical'):
        main.dispatch(parse('build'), ['build'], 'native')


def test_ros_script_sources_profile():
    script = context.ros_script('ros2 topic list', 'remote', Path('/ws'))
    assert script.startswith('source /ws/scripts/env.sh remote || exit 1\n')
    assert script.endswith('ros2 topic list')


def test_forward_without_container_uses_docker_run(monkeypatch):
    monkeypatch.setattr(context, 'running_container', lambda root=None: None)
    cmd, cid, _ = context.forward_command(['build'], tty=False,
                                          docker_args=('--gpu', 'software'))
    assert cid is None
    assert cmd[0].endswith('scripts/docker_run.sh')
    assert cmd[1:] == ['--gpu', 'software', '/ws/riggu', 'build']


def test_forward_execs_into_running_container(monkeypatch):
    monkeypatch.setattr(context, 'running_container', lambda root=None: 'abc123')
    monkeypatch.setenv('RIGGU_ZENOH_ENDPOINT', 'tcp/pi:7447')
    cmd, cid, tag = context.forward_command(['teleop'], tty=True)
    assert cid == 'abc123' and tag
    assert cmd[:4] == ['docker', 'exec', '-i', '-t']
    assert 'RIGGU_ZENOH_ENDPOINT=tcp/pi:7447' in cmd
    assert cmd[-2:] == ['/ws/riggu', 'teleop']
    assert f'/tmp/riggu-{tag}.pid' in cmd[cmd.index('abc123') + 3]
    fresh, cid, _ = context.forward_command(['ci'], tty=False, fresh=True)
    assert fresh[0].endswith('docker_run.sh') and cid is None


# --- sim / robot guards -------------------------------------------------------------

def test_teleop_is_sim_only():
    with pytest.raises(util.Fail, match='simulator only'):
        sim.teleop(parse('teleop'), 'robot')


def test_sim_commands_refuse_on_the_pi():
    with pytest.raises(util.Fail):
        sim.sim(parse('sim'), 'robot')


def test_teleop_publishes_keyboard_input_stamped():
    cmd = sim.TELEOP.format(speed=0.2, turn=1.0)
    assert '-r cmd_vel:=/cmd_vel_key' in cmd and 'stamped:=true' in cmd
    assert 'use_sim_time:=true' in cmd


def test_robot_launch_needs_confirmation_without_terminal(monkeypatch):
    monkeypatch.setattr(sys.stdin, 'isatty', lambda: False)
    with pytest.raises(util.Fail, match='--yes'):
        robot.slam(parse('robot', 'slam'), 'host')


def test_explore_launch_args():
    args = parse('explore', '--max-radius', '2.5', '--name', 'house2', '--bounds', 'b.yaml')
    assert sim.explore_launch_args(args) == {'max_radius': 2.5, 'map_name': 'house2',
                                             'bounds_file': 'b.yaml'}
    assert sim.explore_launch_args(parse('explore')) == {}
    with pytest.raises(util.Fail):
        sim.explore_launch_args(parse('explore', '--name', '../x'))
    with pytest.raises(SystemExit):
        parse('explore', 'go')


def test_robot_explore_launches_but_never_starts(monkeypatch):
    seen = {}
    monkeypatch.setattr(robot, '_start', lambda ctx, line, what, yes: seen.update(line=line))
    robot.explore(parse('robot', 'explore', '--max-radius', '3', '-y'), 'host')
    assert seen['line'] == 'ros2 launch riggu_exploration explore.launch.py max_radius:=3.0'
    with pytest.raises(SystemExit):
        parse('robot', 'explore', 'start')
    assert '/explorer/start' not in Path(robot.__file__).read_text()


def test_robot_commands_never_arm():
    text = Path(robot.__file__).read_text()
    for arming in ('switch_controllers', '--activate', 'arm_switch', 'navigate_to_pose',
                   'waypoints'):
        assert arming not in text


# --- helpers ------------------------------------------------------------------------

def test_packages_found():
    pkgs = util.packages(ROOT)
    assert {'riggu_teleop', 'riggu_gazebo', 'riggu_navigation'} <= set(pkgs)


def test_resolve_map_by_name_and_unknown():
    assert util.resolve_map('house', ROOT).name == 'house.yaml'
    with pytest.raises(util.Fail, match='not found'):
        util.resolve_map('no_such_map', ROOT)


def test_valid_name():
    assert util.valid_name('room_1-a') == 'room_1-a'
    with pytest.raises(util.Fail):
        util.valid_name('../etc')


def test_classify_files(tmp_path):
    (tmp_path / 'scripts').mkdir()
    (tmp_path / 'scripts' / 'tool').write_text('#!/usr/bin/env bash\n')
    for name in ('a.py', 'b.sh', 'c.xacro', 'd.yaml', 'e.md'):
        (tmp_path / name).write_text('')
    got = build.classify(['a.py', 'b.sh', 'c.xacro', 'd.yaml', 'e.md', 'scripts/tool'],
                         tmp_path)
    assert got == {'py': ['a.py'], 'sh': ['b.sh', 'scripts/tool'], 'xml': ['c.xacro'],
                   'yaml': ['d.yaml']}


def test_package_of():
    assert build.package_of(['src/riggu_teleop/config/twist_mux.yaml', 'README.md'],
                            ROOT) == ['riggu_teleop']


def test_hook_skips_checkouts_without_riggu():
    assert '[[ -x $top/riggu ]] || exit 0' in build.HOOK
    assert build.HOOK_MARK in build.HOOK


def test_hooks_install_and_uninstall(tmp_path, monkeypatch):
    subprocess.run(['git', 'init', '-q', str(tmp_path)], check=True)
    monkeypatch.setattr(context, 'ROOT', tmp_path)
    build.hooks_install(parse('hooks', 'install'), 'host')
    hook = tmp_path / '.git' / 'hooks' / 'pre-commit'
    assert hook.read_text() == build.HOOK and hook.stat().st_mode & 0o111
    build.hooks_uninstall(parse('hooks', 'uninstall'), 'host')
    assert not hook.exists()
    hook.write_text('#!/bin/sh\necho mine\n')
    with pytest.raises(util.Fail, match='not riggu'):
        build.hooks_install(parse('hooks', 'install'), 'host')


def test_new_package_files():
    files = dev.render('demo_pkg', True, 'Demo.', ('Ada', 'ada@example.com'), 2026)
    assert set(files) == {'package.xml', 'CMakeLists.txt', 'config/demo_pkg.yaml',
                          'launch/demo_pkg.launch.py', 'README.md', 'CLAUDE.md',
                          'demo_pkg/demo_pkg_node.py', 'test/test_demo_pkg.py'}
    assert "DeclareLaunchArgument('use_sim_time'" in files['launch/demo_pkg.launch.py']
    assert 'ament_lint_auto' in files['CMakeLists.txt']
    assert '<maintainer email="ada@example.com">Ada</maintainer>' in files['package.xml']
    assert 'class DemoPkgNode(Node)' in files['demo_pkg/demo_pkg_node.py']
    for name, text in files.items():
        if name.endswith('.py'):
            compile(text, name, 'exec')
    plain = dev.render('demo_cfg', False, 'Cfg.', ('Ada', 'ada@example.com'), 2026)
    assert 'use_sim_time = ' not in plain['launch/demo_cfg.launch.py']
    assert 'rclpy' not in plain['package.xml']


def test_vscode_tasks_call_valid_commands():
    import json
    import re
    text = (ROOT / '.vscode' / 'tasks.json').read_text()
    data = json.loads(re.sub(r'^\s*//.*$', '', text, flags=re.M))
    inputs = {i['id'] for i in data['inputs']}
    parser, _ = main.build_parser()
    for task in data['tasks']:
        assert task['command'] == '${workspaceFolder}/riggu', task['label']
        args = []
        for arg in task['args']:
            for name in re.findall(r'\$\{input:(\w+)\}', arg):
                assert name in inputs, (task['label'], name)
            sample = 'nav' if arg == '${input:rviz}' else 'riggu_teleop'
            args.append(re.sub(r'\$\{input:\w+\}', sample, arg)
                        .replace('${workspaceFolder}', '.'))
        assert parser.parse_args(args).func, task['label']
