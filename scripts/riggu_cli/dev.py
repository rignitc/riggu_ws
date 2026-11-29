"""Contributing group: new (package scaffold), pr."""

import datetime
import os
import re
import shutil
import subprocess

from riggu_cli import context, templates, util

HOST, ROS = 'host', 'ros'


def register(reg, subcommands):
    """Add the contributor commands."""
    p = reg.add('new', new, HOST, 'scaffold a package under src/ that follows src/CLAUDE.md')
    p.add_argument('name', help='package name: lowercase, [a-z0-9_], e.g. riggu_demo')
    p.add_argument('--python', action='store_true', help='with an example Python node + test')
    p.add_argument('--description', default='', help='one line for package.xml and README')
    p = reg.add('pr', pr, HOST, 'lint + test, push this branch, open a PR into main (gh)')
    p.add_argument('--draft', action='store_true')
    p.add_argument('--no-checks', action='store_true', help='skip riggu lint and riggu test')


def _git(*args):
    return util.output(['git', *args])


def author():
    """(name, email) from git config; fails if unset."""
    name, email = _git('config', 'user.name'), _git('config', 'user.email')
    if not name or not email:
        util.die('set git config user.name and user.email first (package.xml maintainer)')
    return name, email


def render(name, python, description, who, year):
    """{relative path: text} for a new package."""
    author_name, email = who
    lic = templates.LICENSE.format(year=year, author=author_name).rstrip('\n')
    cls = ''.join(part.capitalize() for part in name.split('_')) + 'Node'
    fmt = {'pkg': name, 'description': description, 'author': author_name, 'email': email,
           'year': year, 'license': lic, 'cls': cls}
    files = {
        'package.xml': templates.PACKAGE_XML.format(
            **fmt, python_deps=templates.PYTHON_DEPS if python else '',
            python_test_deps=templates.PYTHON_TEST_DEPS if python else ''),
        'CMakeLists.txt': templates.CMAKE.format(
            **fmt, python_install=templates.PYTHON_INSTALL.format(**fmt) if python else '',
            python_tests=templates.PYTHON_TESTS.format(**fmt) if python else ''),
        f'config/{name}.yaml': templates.CONFIG.format(
            **fmt, node=name if python else '/**',
            params='    rate: 1.0        # Hz\n    prefix: hello\n' if python
            else '    {}\n'),
        f'launch/{name}.launch.py': templates.LAUNCH.format(
            **fmt, node_import='from launch_ros.actions import Node\n' if python else '',
            substitutions='from launch.substitutions import '
            + ('LaunchConfiguration, PathJoinSubstitution' if python else 'PathJoinSubstitution'),
            nodes=templates.LAUNCH_NODE.format(**fmt) if python else templates.LAUNCH_NO_NODE),
        'README.md': templates.README.format(
            **fmt, python_rows=templates.PYTHON_ROWS.format(**fmt) if python else '',
            python_test_note=', `Greeter` logic (pytest)' if python else ''),
        'CLAUDE.md': templates.CLAUDE.format(**fmt),
    }
    if not python:
        # No node yet: nothing uses the use_sim_time dict (flake8 F841).
        launch = files[f'launch/{name}.launch.py']
        files[f'launch/{name}.launch.py'] = re.sub(
            r"    use_sim_time = \{'use_sim_time'.*\n", '', launch)
    if python:
        files[f'{name}/{name}_node.py'] = templates.NODE.format(**fmt)
        files[f'test/test_{name}.py'] = templates.TEST.format(**fmt)
    return files


def new(args, ctx):
    """Write src/<name>/ from templates."""
    name = args.name
    if not re.fullmatch(r'[a-z][a-z0-9_]*[a-z0-9]', name):
        util.die('package names are lowercase [a-z0-9_], start with a letter (REP-144)')
    if name in util.packages():
        util.die(f'package {name} already exists')
    dest = context.ROOT / 'src' / name
    if dest.exists():
        util.die(f'{dest} exists')
    description = args.description or f'{name} for riggu.'
    if not description.endswith('.'):
        description += '.'
    files = render(name, args.python, description, author(), datetime.date.today().year)
    for rel, text in files.items():
        path = dest / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        if rel.endswith('_node.py'):
            path.chmod(0o755)
    os.symlink('CLAUDE.md', dest / 'AGENTS.md')
    util.note(f'created src/{name}/:')
    for rel in sorted([*files, 'AGENTS.md']):
        util.note(f'  {rel}')
    util.note(f'next: riggu build {name} && riggu test {name}; add a row to src/CLAUDE.md and '
              'the root README layout table')
    return 0


def pr(args, ctx):
    """Run the checks, push, and open the PR with gh (never from main)."""
    branch = _git('rev-parse', '--abbrev-ref', 'HEAD')
    if branch in ('', 'HEAD'):
        util.die('not on a branch')
    if branch in ('main', 'master'):
        util.die('on main: create a branch first (git switch -c <topic>; phases use '
                 'phase/<n>-<slug>)')
    if _git('status', '--porcelain'):
        util.die('uncommitted changes: commit or stash them first (git status)')
    if not args.no_checks:
        riggu = str(context.ROOT / 'riggu')
        util.step('riggu lint')
        util.run([riggu, 'lint'])
        util.step('riggu test')
        util.run([riggu, 'test'])
    util.step(f'git push -u origin {branch}')
    util.run(['git', 'push', '-u', 'origin', f'HEAD:refs/heads/{branch}'])
    if not shutil.which('gh'):
        util.die('pushed, but gh is missing: open the PR on GitHub (riggu setup installs gh '
                 'on the dev host)')
    existing = subprocess.run(['gh', 'pr', 'view', '--json', 'url', '-q', '.url'],
                              capture_output=True, text=True, cwd=context.ROOT, check=False)
    if existing.returncode == 0 and existing.stdout.strip():
        util.note(f'PR already open: {existing.stdout.strip()} (updated by the push)')
        return 0
    cmd = ['gh', 'pr', 'create', '--base', 'main', '--head', branch, '--fill']
    if args.draft:
        cmd.append('--draft')
    return util.run(cmd)
