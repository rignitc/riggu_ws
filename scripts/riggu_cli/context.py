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
import time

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


def exec_wrapped(cid, inner, tty, tag):
    """
    Docker exec command that records the inner process's PID in /tmp/riggu-<tag>.pid.

    `docker exec` does not pass signals on; the PID lets the host side interrupt the
    inner process group (forward_signals).
    """
    cmd = ['docker', 'exec', '-i']
    if tty:
        cmd.append('-t')
    cmd += ['-u', 'riggu', '-w', CONTAINER_WS,
            '-e', f'RIGGU_HOST={robot_host()}',
            '-e', f'RIGGU_ZENOH_ENDPOINT={zenoh_endpoint()}',
            cid, 'bash', '-c', f'echo $$ > /tmp/riggu-{tag}.pid; exec "$@"', 'riggu', *inner]
    return cmd


def interrupt_in_container(cid, tag, sig='INT'):
    """Send sig to the process group recorded by exec_wrapped."""
    script = (f'f=/tmp/riggu-{tag}.pid; [ -f $f ] || exit 0; p=$(cat $f); '
              f'kill -{sig} -- -$p 2>/dev/null || kill -{sig} $p 2>/dev/null; true')
    subprocess.run(['docker', 'exec', '-u', 'riggu', cid, 'sh', '-c', script],
                   capture_output=True, timeout=10, check=False)


def run_forwarded(cmd, cid, tag):
    """
    Run a docker exec command; pass SIGINT/SIGTERM/SIGHUP on to the inner process group.

    With a TTY, Ctrl-C already reaches the container as a keystroke; closing the terminal
    (SIGHUP, e.g. a VS Code task's trash icon) or a kill would otherwise orphan the launch.
    """
    import signal

    # Without a TTY, keep docker exec out of our process group: a group-wide signal would
    # end the client first, and the inner command's output with it. With a TTY it needs
    # the terminal's foreground group (keyboard input); Ctrl-C then travels as a keystroke.
    tty = '-t' in cmd[:4]
    proc = subprocess.Popen(cmd, process_group=None if tty else 0)

    def relay(signum, frame):
        # Always SIGINT, like Ctrl-C in a terminal: ros2 launch shuts its nodes down cleanly.
        interrupt_in_container(cid, tag, 'INT')

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, relay)
    try:
        while True:
            try:
                return proc.wait()
            except InterruptedError:
                continue
    finally:
        subprocess.run(['docker', 'exec', '-u', 'riggu', cid, 'rm', '-f', f'/tmp/riggu-{tag}.pid'],
                       capture_output=True, timeout=10, check=False)


def forward_command(argv, tty, fresh=False, docker_args=(), root=ROOT):
    """
    Command line that re-runs `riggu argv` inside the dev container.

    Execs into a running container of this checkout unless `fresh`; otherwise starts one
    through docker_run.sh (which builds the image on first use).

    Returns (cmd, cid, tag): cid and tag are None for docker_run.sh (compose run passes
    signals on itself).
    """
    cid = None if fresh else running_container(root)
    inner = [f'{CONTAINER_WS}/riggu', *argv]
    if cid:
        tag = f'{os.getpid()}-{int(time.time())}'
        return exec_wrapped(cid, inner, tty, tag), cid, tag
    return [str(root / 'scripts' / 'docker_run.sh'), *docker_args, *inner], None, None
