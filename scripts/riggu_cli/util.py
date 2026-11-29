"""Shared helpers: output, subprocess, prompts, workspace lookups."""

import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import time

from riggu_cli import context

_COLOR = sys.stderr.isatty() and os.environ.get('NO_COLOR') is None


def _paint(code, text):
    return f'\033[{code}m{text}\033[0m' if _COLOR else text


def step(msg):
    """Announce a step (stderr, bold blue)."""
    print(_paint('1;34', f'==> {msg}'), file=sys.stderr, flush=True)


def note(msg):
    """Informational line (stderr)."""
    print(msg, file=sys.stderr, flush=True)


def warn(msg):
    """Warning line (stderr, yellow)."""
    print(_paint('33', f'warning: {msg}'), file=sys.stderr, flush=True)


class Fail(Exception):
    """A command failed with a message for the user (main prints it, exit 1)."""

    def __init__(self, msg, code=1):
        super().__init__(msg)
        self.code = code


def die(msg, code=1):
    """Abort the command with an error message."""
    raise Fail(msg, code)


def run(cmd, check=True, env=None, cwd=None, echo=True):
    """Run cmd (list); return its exit code. check=True raises Fail on non-zero."""
    if echo:
        note(_paint('2', '$ ' + shlex.join(str(c) for c in cmd)))
    try:
        proc = subprocess.Popen(cmd, env=env, cwd=cwd or context.ROOT)
    except FileNotFoundError:
        die(f'{cmd[0]}: not found')
    rc = wait_child(proc)
    if check and rc != 0:
        die('interrupted' if rc == 130 else f'{Path(str(cmd[0])).name} exited with {rc}', rc)
    return rc


def wait_child(proc, grace=30.0):
    """
    Wait for proc. On Ctrl-C (or SIGTERM/SIGHUP, see main) keep waiting for it to shut down.

    The interrupt reaches the whole process group (terminal Ctrl-C, or the host relaying it
    into the container), so ros2 launch stops its nodes itself. Exiting early would close
    the launch's stdout mid-shutdown and orphan nodes. After `grace` s the group gets
    SIGTERM, then SIGKILL.
    """
    while True:
        try:
            return proc.wait()
        except KeyboardInterrupt:
            break
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline:
        try:
            proc.wait(timeout=max(0.1, deadline - time.monotonic()))
            return 130
        except subprocess.TimeoutExpired:
            break
        except KeyboardInterrupt:
            continue
    for sig in (signal.SIGTERM, signal.SIGKILL):
        previous = signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            os.killpg(os.getpgrp(), sig) if sig == signal.SIGTERM else proc.kill()
        finally:
            signal.signal(signal.SIGTERM, previous)
        try:
            proc.wait(timeout=5)
            break
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            continue
    return 130


def output(cmd, cwd=None):
    """Stdout of cmd (list), stripped; '' if it fails or is missing."""
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, cwd=cwd or context.ROOT,
                             check=False)
    except FileNotFoundError:
        return ''
    return res.stdout.strip() if res.returncode == 0 else ''


def ros(script, profile, check=True, extra_env=None):
    """Run a bash script with Jazzy + this workspace sourced (scripts/env.sh <profile>)."""
    env = context.ros_env()
    env.update(extra_env or {})
    note(_paint('2', f'$ [{profile}] {script}'))
    return run(['bash', '-c', context.ros_script(script, profile)], check=check, env=env,
               echo=False)


def confirm(question, assume_yes=False):
    """Ask y/N on the terminal. Without a terminal, only assume_yes passes."""
    if assume_yes:
        return True
    if not sys.stdin.isatty():
        die(f'{question} needs confirmation: run it in a terminal, or pass --yes')
    try:
        answer = input(f'{question} [y/N] ')
    except EOFError:
        return False
    return answer.strip().lower() in ('y', 'yes')


def packages(root=None):
    """{name: path} of the ROS packages under src/ (src/external included)."""
    root = root or context.ROOT
    found = {}
    for dirpath, dirnames, filenames in os.walk(root / 'src'):
        if 'COLCON_IGNORE' in filenames:
            dirnames[:] = []
            continue
        if 'package.xml' in filenames:
            text = (Path(dirpath) / 'package.xml').read_text(encoding='utf-8')
            match = re.search(r'<name>\s*([^<\s]+)\s*</name>', text)
            if match:
                found[match.group(1)] = Path(dirpath)
            dirnames[:] = []
            continue
        dirnames[:] = [d for d in dirnames if not d.startswith('.')]
    return dict(sorted(found.items()))


def check_packages(names, root=None):
    """Fail on unknown package names."""
    known = packages(root)
    unknown = [n for n in names if n not in known]
    if unknown:
        die(f'unknown package(s): {" ".join(unknown)} (known: {" ".join(known)})')


def local_maps_dir(root=None):
    """Return <ws>/maps (git-ignored): maps saved in sim or fetched from the Pi."""
    return (root or context.ROOT) / 'maps'


def map_dirs(root=None):
    """Directories searched for `--map NAME`, in order."""
    root = root or context.ROOT
    return [local_maps_dir(root),
            root / 'install' / 'riggu_navigation' / 'share' / 'riggu_navigation' / 'maps',
            root / 'src' / 'riggu_navigation' / 'maps']


def map_names(root=None):
    """Names usable with --map."""
    names = set()
    for d in map_dirs(root):
        if d.is_dir():
            names.update(p.stem for p in d.glob('*.yaml') if p.with_suffix('.pgm').is_file())
    return sorted(names)


def resolve_map(name, root=None):
    """Path of map NAME (see map_dirs) or of a .yaml path."""
    path = Path(name).expanduser()
    if path.suffix == '.yaml' or '/' in name:
        path = path if path.is_absolute() else Path.cwd() / path
        if not path.is_file():
            die(f'map {name}: no such file')
        return path.resolve()
    for d in map_dirs(root):
        if (d / f'{name}.yaml').is_file():
            return d / f'{name}.yaml'
    die(f'map {name}: not found in maps/ or riggu_navigation/maps '
        f'(known: {" ".join(map_names(root)) or "none"})')


def valid_name(name, what='name'):
    """Fail unless name is [A-Za-z0-9_-]+ (map names, sessions)."""
    if not re.fullmatch(r'[A-Za-z0-9_-]+', name):
        die(f'{what} must be [A-Za-z0-9_-]: {name!r}')
    return name
