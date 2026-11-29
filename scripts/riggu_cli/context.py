"""
Where riggu runs, and how a command reaches a Jazzy environment from there.

  container  the dev image (docker_run.sh, devcontainer, CI): RIGGU_CONTAINER=1 or /.dockerenv
  robot      the Pi: native Jazzy on aarch64 with riggu-base or DriveLink installed
  native     any other machine with /opt/ros/jazzy (Ubuntu 24.04 desktop)
  host       no Jazzy (the WSL dev host): ROS commands re-run inside the container

RIGGU_CONTEXT overrides the detection.
"""

import os
from pathlib import Path
import platform
import shlex
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]
CONTAINER_WS = '/ws'
IMAGE = 'riggu_ws:jazzy-dev'
JAZZY = Path('/opt/ros/jazzy/setup.bash')
CONTEXTS = ('container', 'robot', 'native', 'host')

# Profile (scripts/env.sh) a ROS command uses by default in each context.
DEFAULT_PROFILE = {'container': 'sim', 'native': 'sim', 'robot': 'robot'}


def detect(environ=None, root=Path('/')):
    """Return the context name (see module docstring)."""
    env = os.environ if environ is None else environ
    forced = env.get('RIGGU_CONTEXT', '')
    if forced:
        if forced not in CONTEXTS:
            raise SystemExit(f'riggu: RIGGU_CONTEXT must be one of {", ".join(CONTEXTS)}')
        return forced
    if env.get('RIGGU_CONTAINER') == '1' or (root / '.dockerenv').exists():
        return 'container'
    if (root / JAZZY.relative_to('/')).exists():
        robot_markers = ('etc/systemd/system/riggu-base.service', 'etc/drivelink')
        if platform.machine() == 'aarch64' and any((root / m).exists() for m in robot_markers):
            return 'robot'
        return 'native'
    return 'host'


def foreign_ros(environ=None):
    """Name of a sourced non-Jazzy ROS distro, or ''."""
    env = os.environ if environ is None else environ
    distro = env.get('ROS_DISTRO', '')
    return distro if distro and distro != 'jazzy' else ''


def ros_env(environ=None):
    """
    Environment for running Jazzy tools: prefix paths of any sourced workspace removed.

    Same idea as deploy.sh: a shell that sourced another ROS (Lyrical) or workspace must
    not leak into a Jazzy build. env.sh then sources Jazzy and this workspace.
    """
    env = dict(os.environ if environ is None else environ)
    for var in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'PYTHONPATH',
                'ROS_PACKAGE_PATH', 'ROS_DISTRO', 'ROS_VERSION', 'ROS_PYTHON_VERSION'):
        env.pop(var, None)
    return env


def ros_script(script, profile, root=ROOT):
    """Bash -c argument that sources env.sh <profile>, then runs `script` (set -e)."""
    env_sh = shlex.quote(f'{root}/scripts/env.sh')
    return (f'source {env_sh} {profile} || exit 1\n'
            f'set -eo pipefail\n'
            f'{script}')


def running_container(root=ROOT):
    """ID of a running dev container whose /ws is this checkout, or None."""
    if not shutil.which('docker'):
        return None
    try:
        ids = subprocess.run(
            ['docker', 'ps', '-q', '--filter', 'label=com.docker.compose.service=dev',
             '--filter', 'status=running'],
            capture_output=True, text=True, timeout=10, check=False).stdout.split()
        for cid in ids:
            src = subprocess.run(
                ['docker', 'inspect', '-f',
                 '{{range .Mounts}}{{if eq .Destination "/ws"}}{{.Source}}{{end}}{{end}}', cid],
                capture_output=True, text=True, timeout=10, check=False).stdout.strip()
            if src and Path(src).resolve() == root:
                return cid
    except (OSError, subprocess.TimeoutExpired):
        return None
    return None


def ssh_hostname(host):
    """HostName that `ssh -G host` resolves to (the Pi's tailnet name), or host itself."""
    if shutil.which('ssh'):
        out = subprocess.run(['ssh', '-G', host], capture_output=True, text=True,
                             check=False).stdout
        for line in out.splitlines():
            key, _, value = line.partition(' ')
            if key == 'hostname' and value:
                return value
    return host


def robot_host():
    """SSH host of the Pi."""
    return os.environ.get('RIGGU_HOST', 'riggu.local')


def zenoh_endpoint():
    """Zenoh endpoint of the Pi's router (env.sh remote uses the same rule)."""
    return (os.environ.get('RIGGU_ZENOH_ENDPOINT')
            or f'tcp/{ssh_hostname(robot_host())}:7447')


def forward_command(argv, tty, fresh=False, docker_args=(), root=ROOT):
    """
    Command line that re-runs `riggu argv` inside the dev container.

    Execs into a running container of this checkout unless `fresh`; otherwise starts one
    through docker_run.sh (which builds the image on first use).
    """
    cid = None if fresh else running_container(root)
    inner = [f'{CONTAINER_WS}/riggu', *argv]
    if cid:
        cmd = ['docker', 'exec', '-i']
        if tty:
            cmd.append('-t')
        cmd += ['-u', 'riggu', '-w', CONTAINER_WS,
                '-e', f'RIGGU_HOST={robot_host()}',
                '-e', f'RIGGU_ZENOH_ENDPOINT={zenoh_endpoint()}']
        return cmd + [cid, *inner]
    return [str(root / 'scripts' / 'docker_run.sh'), *docker_args, *inner]
