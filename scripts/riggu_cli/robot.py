"""
Robot group: operate the Pi from the laptop (SSH, zenoh remote profile), or on the Pi.

Nothing here arms DriveLink, sends goals or starts waypoint tours (user's choice):
arming stays on the pad. Launches on the Pi ask y/N first and run in a detached tmux
session (`riggu-launch`) so they survive the SSH session.
"""

import os
import shlex
import shutil

from riggu_cli import context, sim, util

HOST, ROS = 'host', 'ros'
SESSION = 'riggu-launch'
LAUNCH_LOG = '/tmp/riggu-launch.log'
LAUNCH_WHAT = '/tmp/riggu-launch.what'
OFFLINE_ENDPOINT = 'tcp/127.0.0.1:17447'
RVIZ = {'nav': ('riggu_navigation', 'navigation.rviz'),
        'slam': ('riggu_navigation', 'mapping.rviz'),
        'explore': ('riggu_exploration', 'exploration.rviz'),
        'robot': ('riggu_gazebo', 'sim.rviz')}


def remote_ws():
    """Workspace on the Pi, as a shell word ($HOME-relative by default)."""
    ws = os.environ.get('RIGGU_REMOTE_WS', '')
    return shlex.quote(ws) if ws else '"$HOME/riggu_ws"'


def register(reg, subcommands):
    """Add `robot` and its actions."""
    p = reg.add('robot', None, HOST,
                'deploy, ssh, status, logs, restart, rviz, slam, nav, explore, stop, map')
    sub = subcommands(p, 'action')

    def act(name, func, summary, where=HOST):
        q = sub.add_parser(name, help=summary, description=summary)
        q.set_defaults(func=func, where=where)
        return q

    q = act('deploy', deploy, 'pull, rosdep, build and restart riggu-base on the Pi '
            '(deploy.sh --remote)')
    q.add_argument('--no-pull', action='store_true')
    q.add_argument('--no-restart', action='store_true')
    q = act('ssh', ssh_shell, 'SSH to the Pi (optionally run a command)')
    q.add_argument('command', nargs='*')
    act('status', status, 'riggu-base, zenoh, DriveLink agent, launch session, power')
    q = act('logs', logs, 'riggu-base journal (or the riggu robot slam/nav output)')
    q.add_argument('-f', '--follow', action='store_true')
    q.add_argument('-n', '--lines', type=int, default=50)
    q.add_argument('--launch', action='store_true', help='output of the slam/nav launch')
    q = act('restart', restart, 'restart riggu-base (comes back disarmed)')
    q.add_argument('--yes', '-y', action='store_true')
    q = act('rviz', rviz, 'RViz on the laptop, connected to the Pi (zenoh remote profile)',
            where=ROS)
    q.add_argument('config', nargs='?', default='nav', choices=list(RVIZ))
    q.add_argument('--offline', action='store_true',
                   help=f'hotspot port-forward ({OFFLINE_ENDPOINT})')
    q = act('slam', slam, 'start slam_toolbox on the Pi (asks first; drive with the pad)')
    q.add_argument('--yes', '-y', action='store_true')
    q = act('nav', nav, 'start Nav2 on a saved Pi map (asks first; goals from RViz)')
    q.add_argument('--map', required=True, help='name in ~/riggu_maps on the Pi, or a path')
    q.add_argument('--yes', '-y', action='store_true')
    q = act('explore', explore, 'start exploration (Nav2 + SLAM + explorer) on the Pi (asks '
            'first; arm, then LB + Y held 1 s starts and stops it)')
    q.add_argument('--max-radius', type=float, help='m from the start pose (0 = unbounded)')
    q.add_argument('--bounds', help='YAML polygon file on the Pi (map frame)')
    q.add_argument('--name', help='saved map name in ~/riggu_maps '
                   '(default explore_<date>_<time>)')
    q.add_argument('--time-limit', type=float, help='s (default explorer.yaml, 1200)')
    q.add_argument('--yes', '-y', action='store_true')
    act('stop', stop, 'stop the slam/nav/explore launch started by riggu robot')
    act('attach', attach, 'attach to the launch terminal (detach: Ctrl-b d)')
    q = act('map', None, 'list, save (on the Pi) or fetch (to maps/) Pi maps')
    msub = subcommands(q, 'action')
    m = msub.add_parser('list', help='maps in ~/riggu_maps on the Pi')
    m.set_defaults(func=map_list, where=HOST)
    m = msub.add_parser('save', help='save the running Pi SLAM map to ~/riggu_maps/<name>')
    m.add_argument('name')
    m.add_argument('--force', action='store_true')
    m.set_defaults(func=map_save, where=HOST)
    m = msub.add_parser('fetch', help='copy ~/riggu_maps/<name>.* from the Pi to maps/')
    m.add_argument('name')
    m.set_defaults(func=map_fetch, where=HOST)


# --- transport ------------------------------------------------------------------------

def _need_ssh(ctx):
    if ctx == 'robot':
        return
    if not shutil.which('ssh'):
        util.die('ssh not installed')
    if ctx == 'container' and not os.path.isdir(os.path.expanduser('~/.ssh')):
        util.die('no ~/.ssh in this container: restart it (docker_run.sh mounts the host '
                 '~/.ssh read-only), or run riggu from a host terminal')


def on_pi(ctx, script, tty=False, check=True):
    """Run a bash script on the Pi: over SSH from elsewhere, directly on the Pi."""
    _need_ssh(ctx)
    if ctx == 'robot':
        return util.run(['bash', '-lc', script], check=check, echo=False)
    cmd = ['ssh', *(['-t'] if tty else []), context.robot_host(),
           'bash -lc ' + shlex.quote(script)]
    return util.run(cmd, check=check, echo=False)


def ros_on_pi(script):
    """Script that sources the robot profile of the Pi's workspace first."""
    return f'source {remote_ws()}/scripts/env.sh robot >/dev/null || exit 1\n{script}'


# --- actions --------------------------------------------------------------------------

def deploy(args, ctx):
    """deploy.sh (--remote from the laptop)."""
    _need_ssh(ctx)
    cmd = [str(context.ROOT / 'scripts' / 'deploy.sh')]
    if ctx != 'robot':
        cmd.append('--remote')
    cmd += [f for f, on in (('--no-pull', args.no_pull), ('--no-restart', args.no_restart))
            if on]
    util.note('deploy pulls the branch checked out on the Pi; push your branch first')
    return util.run(cmd)


def ssh_shell(args, ctx):
    """Interactive SSH (or one command)."""
    if ctx == 'robot':
        util.die('already on the Pi')
    _need_ssh(ctx)
    cmd = ['ssh', '-t', context.robot_host(), *args.command]
    os.execvp(cmd[0], cmd)


STATUS = f"""
for u in rmw-zenohd drivelink-agent riggu-base; do
  printf '%-16s %s\\n' "$u" "$(systemctl is-active "$u")"
done
if tmux has-session -t {SESSION} 2>/dev/null; then
  echo "launch          running: $(cat {LAUNCH_WHAT} 2>/dev/null)"
else
  echo "launch          none (riggu robot slam / nav / explore)"
fi
if command -v vcgencmd >/dev/null; then
  t=$(vcgencmd get_throttled | cut -d= -f2)
  if [ "$t" = 0x0 ]; then echo "power           ok"
  else echo "power           throttled=$t (check the supply)"; fi
fi
echo "uptime         $(uptime -p)"
""".strip()


def status(args, ctx):
    """Service states and the launch session."""
    return on_pi(ctx, STATUS)


def logs(args, ctx):
    """Journalctl -u riggu-base, or the launch log."""
    follow = ' -f' if args.follow else ''
    if args.launch:
        script = (f'[ -f {LAUNCH_LOG} ] || {{ echo "no launch log ({LAUNCH_LOG})"; exit 1; }}\n'
                  f'tail -n {args.lines}{follow} {LAUNCH_LOG}')
    else:
        script = f'journalctl -u riggu-base -n {args.lines} --no-pager{follow}'
    return on_pi(ctx, script, tty=args.follow, check=False)


def restart(args, ctx):
    """Systemctl restart riggu-base."""
    if not util.confirm('restart riggu-base on the Pi? The drive stops and comes back '
                        'disarmed', args.yes):
        return 1
    return on_pi(ctx, 'sudo systemctl restart riggu-base && systemctl is-active riggu-base')


def rviz(args, ctx):
    """rviz2 with the remote profile (the laptop's container)."""
    if ctx == 'robot':
        util.die('no display on the Pi: run riggu robot rviz on the laptop')
    pkg, file = RVIZ[args.config]
    path = context.ROOT / 'install' / pkg / 'share' / pkg / 'rviz' / file
    if not path.is_file():
        util.die(f'{path} missing (riggu build first)')
    extra = {'RIGGU_ZENOH_ENDPOINT': OFFLINE_ENDPOINT} if args.offline else None
    util.step('RViz on the robot: 2D Pose Estimate, then Goal Pose. The pad (deadman) '
              'overrides Nav2 at any time')
    return util.ros(f'rviz2 -d {shlex.quote(str(path))}', 'remote', extra_env=extra)


def _start(ctx, launch, what, assume_yes):
    """Start `launch` (a ros2 launch command line) in the Pi's tmux session."""
    if not util.confirm(f'start {what} on the Pi? It does not arm the drive; arming stays on '
                        'the pad (LB + Start)', assume_yes):
        return 1
    inner = (f'source {remote_ws()}/scripts/env.sh robot && '
             f'{launch} 2>&1 | tee {LAUNCH_LOG}')
    tmux_cmd = shlex.quote('bash -lc ' + shlex.quote(inner))
    script = (f'if tmux has-session -t {SESSION} 2>/dev/null; then\n'
              f'  echo "a launch is already running (riggu robot status); riggu robot stop '
              f'first" >&2; exit 3\nfi\n'
              f'echo {shlex.quote(what)} > {LAUNCH_WHAT}\n'
              f'tmux new-session -d -s {SESSION} -x 200 -y 50 {tmux_cmd}\n'
              f'sleep 3\n'
              f'tmux has-session -t {SESSION} 2>/dev/null || {{ echo "launch exited:"; '
              f'tail -n 20 {LAUNCH_LOG}; exit 1; }}\n'
              f'echo "started {what} (tmux {SESSION}); riggu robot logs --launch -f, '
              f'riggu robot stop"')
    return on_pi(ctx, script)


def slam(args, ctx):
    """slam.launch.py on the Pi."""
    return _start(ctx, 'ros2 launch riggu_navigation slam.launch.py', 'SLAM', args.yes)


def nav(args, ctx):
    """navigation.launch.py map:=... on the Pi."""
    name = args.map
    if '/' in name or name.endswith('.yaml'):
        path = shlex.quote(name)
    else:
        path = f'"$HOME/riggu_maps/{util.valid_name(name, "map name")}.yaml"'
    check = (f'[ -f {path} ] || {{ echo "no map {path} on the Pi (riggu robot map list)" >&2; '
             'exit 1; }')
    if on_pi(ctx, check, check=False) != 0:
        return 1
    return _start(ctx, f'ros2 launch riggu_navigation navigation.launch.py map:={path}',
                  f'Nav2 on {name}', args.yes)


def explore(args, ctx):
    """explore.launch.py on the Pi. Exploration itself starts from the pad only."""
    launch_args = sim.explore_launch_args(args)
    line = ' '.join(['ros2 launch riggu_exploration explore.launch.py',
                     *(f'{k}:={shlex.quote(str(v))}' for k, v in launch_args.items())])
    util.note('when it is up: arm (LB + Start), then hold LB + Y for 1 s to start exploring; '
              'LB + Y again, Back (disarm) or B (estop) stops it')
    return _start(ctx, line, 'exploration', args.yes)


STOP = f"""
tmux has-session -t {SESSION} 2>/dev/null || {{ echo "nothing running"; exit 0; }}
tmux send-keys -t {SESSION} C-c
for _ in $(seq 40); do
  tmux has-session -t {SESSION} 2>/dev/null || {{ echo "stopped"; exit 0; }}
  sleep 0.5
done
tmux kill-session -t {SESSION}; echo "killed after 20 s"
""".strip()


def stop(args, ctx):
    """Ctrl-C the launch session, kill it after 20 s."""
    return on_pi(ctx, STOP)


def attach(args, ctx):
    """Tmux attach to the launch session."""
    return on_pi(ctx, f'tmux attach -t {SESSION}', tty=True, check=False)


def map_list(args, ctx):
    """Ls ~/riggu_maps."""
    # A map is a .yaml with its .pgm (waypoint tours are .yaml too).
    return on_pi(ctx, 'for f in "$HOME"/riggu_maps/*.yaml; do '
                 '[ -f "${f%.yaml}.pgm" ] && basename "${f%.yaml}"; done; true')


def map_save(args, ctx):
    """save_map.sh on the Pi (slam_toolbox writes the pose graph there)."""
    name = util.valid_name(args.name, 'map name')
    force = '--force ' if args.force else ''
    return on_pi(ctx, ros_on_pi(f'{remote_ws()}/scripts/save_map.sh {force}{name}'))


def map_fetch(args, ctx):
    """Scp ~/riggu_maps/<name>.* into maps/."""
    if ctx == 'robot':
        util.die('run riggu robot map fetch on the laptop')
    _need_ssh(ctx)
    name = util.valid_name(args.name, 'map name')
    out = util.local_maps_dir()
    out.mkdir(exist_ok=True)
    util.run(['scp', f'{context.robot_host()}:riggu_maps/{name}.*', f'{out}/'])
    util.note(f'fetched into {out}; sim: riggu nav --map {name} (real maps are git-ignored, '
              'never commit them)')
    return 0
