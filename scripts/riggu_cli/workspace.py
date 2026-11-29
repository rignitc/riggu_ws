"""Setup group: setup, deps, doctor, shell."""

import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys

from riggu_cli import context, util

HOST, ROS = 'host', 'ros'
ROSDEP = ('rosdep install --from-paths src --ignore-src --rosdistro jazzy -y '
          '--skip-keys drivelink_bringup')


def register(reg, subcommands):
    """Add the setup commands."""
    p = reg.add('setup', setup, HOST,
                'first-time setup: Docker + image (dev host) or Jazzy (native), deps, build')
    p.add_argument('--no-gpu', action='store_true', help='setup_host_tools.sh --no-gpu')
    p.add_argument('--no-gh', action='store_true', help='setup_host_tools.sh --no-gh')
    reg.add('deps', deps, ROS, 'import riggu.repos into src/external/ and run rosdep')
    p = reg.add('doctor', doctor, HOST,
                'check the environment and print a fix for each problem')
    p.add_argument('--no-robot', action='store_true', help='skip the SSH and zenoh checks')
    reg.add('shell', shell, HOST, 'interactive shell in the Jazzy dev container')


def docker_ok():
    """Return True if the Docker daemon answers."""
    return bool(shutil.which('docker')) and subprocess.run(
        ['docker', 'info'], capture_output=True, check=False).returncode == 0


def image_present():
    """Return True if the dev image exists."""
    return subprocess.run(['docker', 'image', 'inspect', context.IMAGE],
                          capture_output=True, check=False).returncode == 0


def setup(args, ctx):
    """Install what this machine needs, then the source deps."""
    riggu = str(context.ROOT / 'riggu')
    if ctx == 'robot':
        util.die('on the Pi: scripts/setup_local.sh --profile robot, then riggu robot deploy '
                 '(README "Pi setup")')
    if ctx == 'container':
        util.note('already in the dev container: running deps only')
        return deps(args, ctx)
    if ctx == 'native':
        util.step('Jazzy, Gazebo, Nav2 (scripts/setup_local.sh --profile dev)')
        util.run([str(context.ROOT / 'scripts' / 'setup_local.sh'), '--profile', 'dev'])
        util.run([riggu, 'deps'])
        util.run([riggu, 'build'])
        return util.run([riggu, 'doctor', '--no-robot'], check=False)
    if not docker_ok() or not shutil.which('gh'):
        util.step('Docker Engine, NVIDIA toolkit, gh (scripts/setup_host_tools.sh, sudo)')
        flags = [f for f, on in (('--no-gpu', args.no_gpu), ('--no-gh', args.no_gh)) if on]
        util.run(['sudo', str(context.ROOT / 'scripts' / 'setup_host_tools.sh'), *flags])
        if not docker_ok():
            util.die('Docker is installed but not usable yet: log out and back in (docker '
                     'group), then run riggu setup again')
    util.step('dev image (scripts/docker_run.sh --build; first build takes a while)')
    util.run([str(context.ROOT / 'scripts' / 'docker_run.sh'), '--build', 'true'])
    util.run([riggu, 'deps'])
    util.run([riggu, 'build'])
    util.step('setup done. Next: riggu sim (and riggu teleop in a second terminal)')
    return util.run([riggu, 'doctor', '--no-robot'], check=False)


def deps(args, ctx):
    """Vcs import + rosdep."""
    script = 'mkdir -p src/external\nvcs import --input riggu.repos src/external\n'
    if ctx == 'container':
        script += 'sudo apt-get update -qq\n'
    script += ROSDEP
    if ctx == 'robot':
        # The Pi has no Gazebo: same package set as deploy.sh.
        script = script.replace('--from-paths src',
                                '--from-paths $(colcon list --base-paths src --paths-only '
                                '--packages-skip riggu_gazebo)')
    util.step('source deps (riggu.repos) and rosdep')
    return util.ros(script, context.DEFAULT_PROFILE[ctx])


def shell(args, ctx):
    """Interactive container shell."""
    if ctx != 'host':
        util.die(f'already on {ctx}: this shell is the environment (source scripts/env.sh '
                 f'{context.DEFAULT_PROFILE[ctx]})')
    cid = context.running_container()
    cmd = (['docker', 'exec', '-it', '-u', 'riggu', '-w', context.CONTAINER_WS, cid, 'bash', '-l']
           if cid else [str(context.ROOT / 'scripts' / 'docker_run.sh')])
    os.execvp(cmd[0], cmd)


# --- doctor --------------------------------------------------------------------------

class Report:
    """Collects check results and prints them as they come."""

    def __init__(self):
        self.failed = 0
        self.warned = 0

    def ok(self, what):
        """Record a passing check."""
        print(f'  ok    {what}')

    def warn(self, what, fix):
        """Record a check that works but needs attention."""
        self.warned += 1
        print(f'  WARN  {what}\n        fix: {fix}')

    def fail(self, what, fix):
        """Record a failed check."""
        self.failed += 1
        print(f'  FAIL  {what}\n        fix: {fix}')


def repos_names(root=None):
    """Repository directories listed in riggu.repos."""
    text = ((root or context.ROOT) / 'riggu.repos').read_text(encoding='utf-8')
    return re.findall(r'^  (\S+):\s*$', text, flags=re.M)


def check_ros_distro(rep, ctx):
    """Check for a non-Jazzy ROS (the host's Lyrical) sourced in this shell."""
    distro = context.foreign_ros()
    if not distro:
        rep.ok('no other ROS distro sourced')
    elif ctx == 'host':
        rep.warn(f'ROS {distro} is sourced in this shell (riggu itself still uses the '
                 'container)', "don't run colcon or ros2 here; open a new shell without "
                 f'sourcing /opt/ros/{distro}')
    else:
        rep.fail(f'ROS {distro} is sourced; riggu needs Jazzy',
                 'open a new shell without it')


def check_docker(rep):
    """Docker Engine, the docker group, buildx, the image, display and GPU."""
    if not shutil.which('docker'):
        rep.fail('docker not installed', 'riggu setup (runs scripts/setup_host_tools.sh)')
        return
    res = subprocess.run(['docker', 'info'], capture_output=True, text=True, check=False)
    if res.returncode != 0:
        in_group = 'docker' in util.output(['id', '-nG']).split()
        rep.fail('Docker daemon not reachable',
                 'sudo systemctl start docker' if in_group else
                 'sudo usermod -aG docker $USER, then log out and back in')
        return
    rep.ok('Docker daemon reachable')
    if subprocess.run(['docker', 'buildx', 'version'], capture_output=True,
                      check=False).returncode == 0:
        rep.ok('docker buildx works')
    else:
        rep.fail('docker buildx broken (often a stale Docker Desktop plugin symlink in '
                 '/usr/local/lib/docker/cli-plugins)',
                 'ln -s /usr/libexec/docker/cli-plugins/docker-buildx '
                 '~/.docker/cli-plugins/docker-buildx')
    if image_present():
        rep.ok(f'image {context.IMAGE} present')
    else:
        rep.fail(f'image {context.IMAGE} missing',
                 'riggu setup (or scripts/docker_run.sh --build)')
    res = subprocess.run([str(context.ROOT / 'scripts' / 'docker_run.sh'), '--write-override'],
                         capture_output=True, text=True, check=False)
    match = re.search(r'display=(\S+) gpu=(\S+)', res.stderr)
    if not match:
        rep.fail('docker_run.sh display/GPU detection failed', res.stderr.strip()[-200:])
        return
    display, gpu = match.groups()
    if display == 'none':
        rep.warn('no display found: Gazebo and RViz can only run headless',
                 'WSL: update WSL for WSLg; Linux: run from a desktop session')
    else:
        rep.ok(f'display {display}')
    if gpu == 'software':
        rep.warn('no GPU passthrough: software rendering (slow Gazebo)',
                 'install the GPU driver; NVIDIA: riggu setup (nvidia-container-toolkit)')
    else:
        rep.ok(f'GPU {gpu}')


def check_workspace(rep, ctx):
    """src/external imported, workspace built."""
    root = context.ROOT
    missing = [n for n in repos_names(root) if not (root / 'src' / 'external' / n).is_dir()]
    if missing:
        rep.fail(f'src/external/ missing {", ".join(missing)}', 'riggu deps')
    else:
        rep.ok('src/external/ imported (riggu.repos)')
    pkgs = [n for n, p in util.packages(root).items() if 'external' not in p.parts]
    if ctx == 'robot':
        pkgs = [p for p in pkgs if p != 'riggu_gazebo']
    unbuilt = [p for p in pkgs if not (root / 'install' / p).is_dir()]
    if not (root / 'install' / 'setup.bash').is_file():
        rep.fail('workspace not built', 'riggu build')
    elif unbuilt:
        rep.warn(f'not built: {", ".join(unbuilt)}', 'riggu build')
    else:
        rep.ok('workspace built (install/)')
    if ctx == 'native' and not context.JAZZY.exists():
        rep.fail('/opt/ros/jazzy missing', 'riggu setup')


def check_robot(rep, ctx):
    """SSH to the Pi and its zenoh router."""
    host = context.robot_host()
    if ctx == 'container' and not (Path.home() / '.ssh').is_dir():
        rep.warn('no ~/.ssh in the container (created before the SSH mount existed?)',
                 'restart the container: exit it, or "Rebuild Container" in VS Code')
    res = subprocess.run(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', host, 'true'],
                         capture_output=True, text=True, check=False)
    if res.returncode == 0:
        rep.ok(f'ssh {host}')
    else:
        rep.fail(f'ssh {host}: {res.stderr.strip().splitlines()[-1] if res.stderr else "failed"}',
                 'map riggu.local in ~/.ssh/config (config/README.md); offline: '
                 'RIGGU_HOST=riggu-local after scripts/windows/riggu_portproxy.ps1')
    endpoint = context.zenoh_endpoint()
    match = re.fullmatch(r'tcp/\[?([^\]]+?)\]?:(\d+)', endpoint)
    if not match:
        rep.warn(f'zenoh endpoint {endpoint}: not tcp/<host>:<port>', 'set RIGGU_ZENOH_ENDPOINT')
        return
    try:
        socket.create_connection((match.group(1), int(match.group(2))), timeout=5).close()
        rep.ok(f'zenoh router {endpoint} reachable')
    except OSError as err:
        rep.fail(f'zenoh router {endpoint}: {err}',
                 'on the Pi: systemctl status rmw-zenohd; offline: '
                 'RIGGU_ZENOH_ENDPOINT=tcp/127.0.0.1:17447')


def doctor(args, ctx):
    """Run every check for this context; exit 1 if any failed."""
    print(f'riggu doctor: context {ctx}, workspace {context.ROOT}')
    rep = Report()
    check_ros_distro(rep, ctx)
    if ctx == 'host':
        check_docker(rep)
        if not shutil.which('gh'):
            rep.warn('gh (GitHub CLI) missing: riggu pr needs it', 'riggu setup')
    check_workspace(rep, ctx)
    if not args.no_robot and ctx != 'robot':
        check_robot(rep, ctx)
    print(f'\n{rep.failed} failed, {rep.warned} warnings' if rep.failed or rep.warned
          else '\nall good')
    sys.stdout.flush()
    return 1 if rep.failed else 0
