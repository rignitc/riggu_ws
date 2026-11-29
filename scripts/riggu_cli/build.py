"""Build and test group: build, clean, test, lint, ci, hooks."""

from pathlib import Path
import shutil

from riggu_cli import context, util

HOST, ROS = 'host', 'ros'
HEADLESS = ('--display', 'none', '--gpu', 'software')
SMOKE = ('RIGGU_SIM_TEST=1 colcon test --packages-select riggu_gazebo '
         '--event-handlers console_direct+ --ctest-args -R test_sim_smoke\n'
         'colcon test-result --verbose --test-result-base build/riggu_gazebo')
HOOK_MARK = '# riggu pre-commit hook'
HOOK = f"""#!/usr/bin/env bash
{HOOK_MARK} (riggu hooks install). Skip once: git commit --no-verify
top=$(git rev-parse --show-toplevel) || exit 0
# Checkouts without the riggu CLI (older branches in other worktrees) commit as before.
[[ -x $top/riggu ]] || exit 0
exec "$top/riggu" lint --staged
"""

PY = ('.py',)
SH = ('.sh', '.bash')
XML = ('.xml', '.xacro', '.urdf', '.sdf', '.launch')
YAML = ('.yaml', '.yml')


def register(reg, subcommands):
    """Add the build and test commands."""
    p = reg.add('build', build, ROS, 'colcon build (all, or the named packages and their deps)')
    p.add_argument('packages', nargs='*', metavar='PKG')
    p = reg.add('clean', clean, HOST, 'remove build/install/log (or named packages)')
    p.add_argument('packages', nargs='*', metavar='PKG')
    p.add_argument('--yes', '-y', action='store_true', help="don't ask")
    p = reg.add('test', test, ROS, 'build, then colcon test + test-result (all or named packages)')
    p.add_argument('packages', nargs='*', metavar='PKG')
    p.add_argument('--sim', action='store_true',
                   help='also the headless Gazebo smoke test (RIGGU_SIM_TEST=1)')
    p.add_argument('--no-build', action='store_true', help='skip the build step')
    p = reg.add('lint', lint, ROS,
                'ruff, shellcheck, xmllint, yamllint on changed files (+ ament linters)')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--staged', action='store_true',
                      help='staged files only, fast (the pre-commit hook)')
    mode.add_argument('--all', action='store_true', help='every tracked file')
    p.add_argument('--fix', action='store_true', help='ruff --fix')
    p = reg.add('ci', ci, ROS, 'run the CI steps locally (headless, software rendering)',
                fresh=True, docker_args=HEADLESS)
    p.add_argument('--no-deps', action='store_true', help='skip vcs import + rosdep (offline)')
    p.add_argument('--no-sim', action='store_true', help='skip the Gazebo smoke test')
    p = reg.add('hooks', None, HOST, 'install/uninstall the opt-in pre-commit hook (riggu lint)')
    sub = subcommands(p, 'action')
    for name, func in (('install', hooks_install), ('uninstall', hooks_uninstall)):
        q = sub.add_parser(name, help=f'{name} the pre-commit hook')
        q.set_defaults(func=func)
        if name == 'install':
            q.add_argument('--force', action='store_true', help='replace a foreign hook')


def _skip(ctx):
    """Colcon args for packages this machine can't build (the Pi has no Gazebo)."""
    return ' --packages-skip riggu_gazebo' if ctx == 'robot' else ''


def _select(packages, flag):
    return f' {flag} {" ".join(packages)}' if packages else ''


def build(args, ctx):
    """Colcon build --symlink-install."""
    util.check_packages(args.packages)
    util.step('colcon build')
    # Jazzy only: env.sh also sources install/ of this workspace, which colcon then warns
    # about (and would chain it into the new setup files), so source Jazzy directly.
    script = ('source /opt/ros/jazzy/setup.bash\n'
              'colcon build --symlink-install'
              + _select(args.packages, '--packages-up-to') + _skip(ctx))
    util.run(['bash', '-c', script], env=context.ros_env(), echo=False)
    util.note('built. Next: riggu test, or riggu sim')
    return 0


def clean(args, ctx):
    """Delete build products."""
    root = context.ROOT
    if args.packages:
        util.check_packages(args.packages)
        targets = [root / d / p for p in args.packages for d in ('build', 'install')]
    else:
        targets = [root / d for d in ('build', 'install', 'log')]
    targets = [t for t in targets if t.exists() or t.is_symlink()]
    if not targets:
        util.note('nothing to clean')
        return 0
    rel = ' '.join(str(t.relative_to(root)) for t in targets)
    if not util.confirm(f'delete {rel}?', args.yes):
        return 1
    for t in targets:
        shutil.rmtree(t) if t.is_dir() and not t.is_symlink() else t.unlink()
    util.note(f'deleted {rel}')
    return 0


def test(args, ctx):
    """Build, colcon test, then test-result (its exit code is the verdict)."""
    util.check_packages(args.packages)
    if not args.no_build:
        build(args, ctx)
    util.step('colcon test')
    script = ('colcon test --event-handlers console_cohesion+'
              + _select(args.packages, '--packages-select') + _skip(ctx))
    if args.packages:
        script += ''.join(f'\ncolcon test-result --verbose --test-result-base build/{p}'
                          for p in args.packages)
    else:
        script += '\ncolcon test-result --verbose'
    util.ros(script, context.DEFAULT_PROFILE[ctx])
    if args.sim:
        if ctx == 'robot':
            util.die('--sim: no Gazebo on the Pi')
        util.step('Gazebo smoke test (headless)')
        util.ros(SMOKE, context.DEFAULT_PROFILE[ctx])
    return 0


# --- lint ----------------------------------------------------------------------------

def changed_files(staged=False, every=False, root=None):
    """Tracked or new files to lint, relative to the repo root (src/external excluded)."""
    root = root or context.ROOT
    if every:
        names = util.output(['git', 'ls-files'], cwd=root).splitlines()
    elif staged:
        names = util.output(['git', 'diff', '--cached', '--name-only', '--diff-filter=ACMR'],
                            cwd=root).splitlines()
    else:
        base = (util.output(['git', 'merge-base', 'HEAD', 'origin/main'], cwd=root)
                or util.output(['git', 'merge-base', 'HEAD', 'main'], cwd=root) or 'HEAD')
        names = util.output(['git', 'diff', '--name-only', '--diff-filter=ACMR', base],
                            cwd=root).splitlines()
        names += util.output(['git', 'ls-files', '--others', '--exclude-standard'],
                             cwd=root).splitlines()
    files = sorted({n for n in names if n and not n.startswith('src/external/')})
    return [f for f in files if (root / f).is_file()]


def _is_shell(path):
    if path.suffix in SH:
        return True
    try:
        with open(path, 'rb') as f:
            first = f.readline(100)
    except OSError:
        return False
    return path.suffix == '' and first.startswith(b'#!') and b'bash' in first


def classify(files, root=None):
    """{'py': [...], 'sh': [...], 'xml': [...], 'yaml': [...]}."""
    root = root or context.ROOT
    out = {'py': [], 'sh': [], 'xml': [], 'yaml': []}
    for f in files:
        path = root / f
        if path.suffix in PY or f == 'scripts/riggu':
            out['py'].append(f)
        elif _is_shell(path):
            out['sh'].append(f)
        elif path.suffix in XML or f.endswith('.launch.xml'):
            out['xml'].append(f)
        elif path.suffix in YAML:
            out['yaml'].append(f)
    return out


def package_of(files, root=None):
    """Return the names of the packages that contain any of files."""
    root = root or context.ROOT
    hit = set()
    for name, path in util.packages(root).items():
        rel = path.relative_to(root).as_posix() + '/'
        if any(f.startswith(rel) for f in files):
            hit.add(name)
    return sorted(hit)


def lint(args, ctx):
    """Lint changed files; without --staged also the ament linters of touched packages."""
    files = changed_files(args.staged, args.all)
    groups = classify(files)
    tools = {
        'py': ['ruff', 'check', '--fix'] if args.fix else ['ruff', 'check'],
        'sh': ['shellcheck'],
        'xml': ['xmllint', '--noout'],
        'yaml': ['yamllint', '-c', str(context.ROOT / '.yamllint')],
    }
    failed = []
    for kind, names in groups.items():
        if not names:
            continue
        if not shutil.which(tools[kind][0]):
            util.warn(f'{tools[kind][0]} not installed: {len(names)} {kind} file(s) unchecked')
            continue
        util.step(f'{tools[kind][0]}: {len(names)} file(s)')
        if util.run(tools[kind] + names, check=False) != 0:
            failed.append(tools[kind][0])
    if not files:
        util.note('no changed files')
    if not args.staged:
        pkgs = package_of(files) if not args.all else [
            n for n, p in util.packages().items() if 'external' not in p.parts]
        if pkgs:
            util.step(f'ament linters: {" ".join(pkgs)}')
            script = (f'colcon build --symlink-install --packages-select {" ".join(pkgs)}\n'
                      f'colcon test --packages-select {" ".join(pkgs)} --ctest-args -L linter\n'
                      + ''.join(f'colcon test-result --test-result-base build/{p}\n'
                                for p in pkgs))
            if util.ros(script, context.DEFAULT_PROFILE[ctx], check=False) != 0:
                failed.append('ament linters')
    if failed:
        util.die(f'lint failed: {", ".join(failed)}')
    util.note('lint ok')
    return 0


# --- ci ------------------------------------------------------------------------------

def ci(args, ctx):
    """Run the CI workflow's steps in its order (.github/workflows/ci.yml)."""
    if ctx == 'robot':
        util.die('riggu ci runs in the dev container (dev host or devcontainer), not on the Pi')
    profile = context.DEFAULT_PROFILE[ctx]
    util.step('ci: shellcheck')
    util.run(['bash', '-c', 'shellcheck --version | head -2 && shellcheck scripts/*.sh '
              'scripts/*.bash'])
    util.step('ci: python (ruff, riggu CLI tests)')
    util.run(['ruff', 'check', '.'])
    util.run(['python3', '-m', 'pytest', '-q', '-p', 'no:cacheprovider',
              'scripts/riggu_cli/tests'])
    util.step('ci: rosdep, colcon build, colcon test')
    script = ''
    if not args.no_deps:
        script += ('sudo apt-get update -qq\nmkdir -p src/external\n'
                   'vcs import --input riggu.repos src/external\n'
                   'rosdep install --from-paths src --ignore-src --rosdistro jazzy -y '
                   '--skip-keys drivelink_bringup\n')
    script += ('colcon build --symlink-install --event-handlers console_direct+\n'
               'colcon test --event-handlers console_direct+\n'
               'colcon test-result --verbose')
    util.ros(script, profile)
    if not args.no_sim:
        util.step('ci: Gazebo smoke test')
        util.ros(SMOKE, profile)
    util.note('ci ok')
    return 0


# --- hooks ---------------------------------------------------------------------------

def hook_path(root=None):
    """pre-commit hook path (shared by every worktree of the repo)."""
    hooks = util.output(['git', 'rev-parse', '--path-format=absolute', '--git-path', 'hooks'],
                        cwd=root or context.ROOT)
    if not hooks:
        util.die('not a git checkout')
    return Path(hooks) / 'pre-commit'


def hooks_install(args, ctx):
    """Write the pre-commit hook."""
    path = hook_path()
    if path.exists() and HOOK_MARK not in path.read_text(errors='replace') and not args.force:
        util.die(f"{path} exists and is not riggu's; --force replaces it")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(HOOK)
    path.chmod(0o755)
    util.note(f'installed {path}: every commit runs riggu lint --staged '
              '(git commit --no-verify skips it)')
    return 0


def hooks_uninstall(args, ctx):
    """Remove riggu's pre-commit hook."""
    path = hook_path()
    if not path.exists():
        util.note('no pre-commit hook')
    elif HOOK_MARK not in path.read_text(errors='replace'):
        util.die(f"{path} is not riggu's; left alone")
    else:
        path.unlink()
        util.note(f'removed {path}')
    return 0

