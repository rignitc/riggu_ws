"""Argument parsing, the command listing, and context dispatch."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys

from riggu_cli import build, context, dev, robot, sim, util, workspace

# Command groups in listing order: (title, module). Each module has register(add).
GROUPS = [
    ('Setup', workspace),
    ('Build and test', build),
    ('Simulation', sim),
    ('Robot (laptop -> Pi; never arms)', robot),
    ('Contributing', dev),
]

# Where a command runs. HOST: wherever riggu was started (no ROS needed).
# ROS: needs Jazzy; on the dev host riggu re-runs itself in the dev container.
HOST, ROS = 'host', 'ros'


class Registry:
    """Collects top-level commands per group for the listing."""

    def __init__(self, sub):
        self.sub = sub
        self.listing = []

    def group(self, title):
        """Start a listing group."""
        self.listing.append((title, []))

    def add(self, name, func, where, summary, fresh=False, docker_args=(), **kwargs):
        """Add a top-level command; returns its parser."""
        parser = self.sub.add_parser(name, help=summary, description=summary, **kwargs)
        parser.set_defaults(func=func, where=where, fresh=fresh, docker_args=docker_args)
        self.listing[-1][1].append((name, summary))
        return parser


def subcommands(parser, title='command'):
    """Nested subcommands (e.g. `robot map save`) for a parser."""
    sub = parser.add_subparsers(title=title, metavar=title.upper())
    sub.required = True
    return sub


def build_parser():
    """Build the argparse tree and the grouped listing."""
    parser = argparse.ArgumentParser(
        prog='riggu', add_help=True,
        description='Common riggu workspace tasks. Guide: docs/GETTING_STARTED.md')
    sub = parser.add_subparsers(metavar='COMMAND')
    reg = Registry(sub)
    for title, module in GROUPS:
        reg.group(title)
        module.register(reg, subcommands)
    comp = sub.add_parser('_complete', help=argparse.SUPPRESS)
    comp.add_argument('words', nargs='*')
    comp.set_defaults(func=complete, where=HOST, fresh=False, docker_args=())
    env = sub.add_parser('_env', help=argparse.SUPPRESS)
    env.add_argument('output')
    env.set_defaults(func=write_env, where=ROS, fresh=False, docker_args=())
    return parser, reg.listing


def listing_text(listing, ctx):
    """`riggu` with no arguments: commands by group."""
    where = {
        'host': 'dev host: ROS commands run in the Jazzy container',
        'container': 'Jazzy container (profile sim)',
        'native': 'native Jazzy (profile sim)',
        'robot': 'the Pi (profile robot)',
    }[ctx]
    lines = [f'usage: riggu <command> [options]      context: {where}', '']
    width = max(len(name) for _, cmds in listing for name, _ in cmds) + 2
    for title, cmds in listing:
        lines.append(title)
        lines += [f'  {name:<{width}}{text}' for name, text in cmds]
        lines.append('')
    lines.append("'riggu <command> --help' for options. "
                 'New here? docs/GETTING_STARTED.md')
    return '\n'.join(lines)


def _candidates(parser, words):
    """Completion candidates after `words` (bash completion; see riggu-completion.bash)."""
    node = parser
    for word in words:
        actions = [a for a in node._actions if isinstance(a, argparse._SubParsersAction)]
        if actions and word in actions[0].choices:
            node = actions[0].choices[word]
    prev = words[-1] if words else ''
    if prev in ('--map',):
        return util.map_names()
    out = []
    for action in node._actions:
        if isinstance(action, argparse._SubParsersAction):
            out += [c for c in action.choices if not c.startswith('_')]
        elif action.help != argparse.SUPPRESS:
            out += action.option_strings
            if action.dest == 'packages':
                out += list(util.packages())
            if action.choices and not action.option_strings:
                out += [str(c) for c in action.choices]
    return out


def complete(args, ctx):
    """
    Hidden `_complete WORDS...`: print candidates, one per line.

    `_complete @packages` / `@maps` list only those (VS Code task pickers).
    """
    if args.words == ['@packages']:
        out = [n for n, p in util.packages().items() if 'external' not in p.parts]
    elif args.words == ['@maps']:
        out = util.map_names()
    else:
        parser, _ = build_parser()
        out = _candidates(parser, args.words)
    print('\n'.join(out))
    return 0


def write_env(args, ctx):
    """
    Hidden `_env FILE`: the sim profile's environment as KEY=VALUE (VS Code envFile).

    Lets the Python debugger run a node with Jazzy + this workspace (devcontainer).
    """
    script = 'env -0'
    res = subprocess.run(['bash', '-c', context.ros_script(script, 'sim')],
                         capture_output=True, env=context.ros_env(), check=False)
    if res.returncode != 0:
        util.die('could not source scripts/env.sh sim')
    keep = ('PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH',
            'COLCON_PREFIX_PATH', 'ROS_', 'RMW_', 'ZENOH_', 'RIGGU_')
    lines = []
    for item in res.stdout.decode(errors='replace').split('\0'):
        key, _, value = item.partition('=')
        if key.startswith(keep) and '\n' not in value:
            lines.append(f'{key}={value}')
    Path(args.output).write_text('\n'.join(sorted(lines)) + '\n')
    util.note(f'wrote {args.output} ({len(lines)} variables)')
    return 0


def dispatch(args, argv, ctx):
    """Run args.func here, or re-run riggu in the dev container."""
    if args.where == ROS and ctx == 'host':
        tty = sys.stdin.isatty() and sys.stdout.isatty()
        cmd, cid, tag = context.forward_command(argv, tty, fresh=args.fresh,
                                                docker_args=args.docker_args)
        if cid is None:
            os.execvp(cmd[0], cmd)
        util.note(f'riggu: running in container {cid[:12]}')
        return context.run_forwarded(cmd, cid, tag)
    if args.where == ROS and ctx in ('native', 'robot') and context.foreign_ros():
        util.die(f'ROS {context.foreign_ros()} is sourced in this shell; riggu needs Jazzy. '
                 'Open a new shell without it.')
    return args.func(args, ctx) or 0


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    """Entry point: parse, then dispatch by context."""
    argv = sys.argv[1:] if argv is None else argv
    parser, listing = build_parser()
    ctx = context.detect()
    if not argv:
        print(listing_text(listing, ctx))
        return 0
    args = parser.parse_args(argv)
    # A closed terminal (SIGHUP) or kill (SIGTERM) shuts down like Ctrl-C (util.wait_child).
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _interrupt)
    if not hasattr(args, 'func'):
        print(listing_text(listing, ctx))
        return 2
    try:
        return dispatch(args, argv, ctx)
    except util.Fail as err:
        print(f'riggu: {err}', file=sys.stderr)
        return err.code
    except KeyboardInterrupt:
        return 130
