"""Simulation group: sim, slam, nav, explore, rviz, teleop, map (profile sim, use_sim_time)."""

from pathlib import Path
import shlex

from riggu_cli import context, util

HOST, ROS = 'host', 'ros'
RVIZ = {
    'sim': ('riggu_gazebo', 'sim.rviz'),
    'nav': ('riggu_navigation', 'navigation.rviz'),
    'slam': ('riggu_navigation', 'mapping.rviz'),
    'explore': ('riggu_exploration', 'exploration.rviz'),
}
EXPLORE_SERVICE = 'ros2 service call /explorer/{action} std_srvs/srv/Trigger'
TELEOP = ('ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args '
          '-p stamped:=true -p frame_id:=base_footprint -p use_sim_time:=true '
          '-p speed:={speed} -p turn:={turn} -r cmd_vel:=/cmd_vel_key')


def register(reg, subcommands):
    """Add the simulation commands."""
    p = reg.add('sim', sim, ROS, 'Gazebo house world + robot + RViz')
    p.add_argument('--headless', action='store_true', help='server only, no GUI or RViz')
    p.add_argument('--no-rviz', action='store_true', help='Gazebo GUI without RViz')
    p.add_argument('--world', default='house',
                   help='world name (riggu_gazebo/worlds) or .sdf path')
    p = reg.add('slam', slam, ROS, 'map the sim world with slam_toolbox (sim must be running)')
    p.add_argument('--no-rviz', action='store_true')
    p = reg.add('nav', nav, ROS, 'Nav2 on a saved map in sim (sim must be running)')
    p.add_argument('--map', default='house', help='map name (maps/, riggu_navigation/maps) or '
                   '.yaml path (default house)')
    p.add_argument('--slam', action='store_true', help='navigate while mapping (no --map)')
    p.add_argument('--no-rviz', action='store_true')
    p = reg.add('explore', explore, ROS, 'autonomous exploration in sim: Nav2 + SLAM + explorer '
                '(explore start|stop to run it)')
    p.add_argument('action', nargs='?', choices=['start', 'stop'],
                   help='start/stop the running explorer (default: launch it)')
    p.add_argument('--max-radius', type=float, help='m from the start pose (0 = unbounded)')
    p.add_argument('--bounds', help='YAML polygon [[x, y], ...] in the map frame')
    p.add_argument('--name', help='saved map name in maps/ (default explore_<date>_<time>)')
    p.add_argument('--time-limit', type=float, help='s (default explorer.yaml, 1200)')
    p.add_argument('--no-rviz', action='store_true')
    p = reg.add('teleop', teleop, ROS, 'drive the sim robot from the keyboard (/cmd_vel_key)')
    p.add_argument('--speed', type=float, default=0.2, help='m/s (default 0.2)')
    p.add_argument('--turn', type=float, default=1.0, help='rad/s (default 1.0)')
    p = reg.add('rviz', rviz, ROS, 'RViz for the sim: sim (default), nav, slam, or the model')
    p.add_argument('config', nargs='?', default='sim', choices=[*RVIZ, 'model'])
    p = reg.add('map', None, ROS, 'save the sim SLAM map to maps/<name> (map save NAME)')
    sub = subcommands(p, 'action')
    q = sub.add_parser('save', help='save the running slam_toolbox map (+ pose graph)')
    q.add_argument('name')
    q.add_argument('--force', action='store_true', help='overwrite')
    q.set_defaults(func=map_save)


def _sim_only(ctx, what):
    if ctx == 'robot':
        util.die(f'riggu {what} is for the simulator. On the robot use riggu robot ... '
                 '(from the laptop) or the README "Daily robot use"')


def _launch(pkg, launch_file, **launch_args):
    args = ' '.join(f'{k}:={shlex.quote(str(v))}' for k, v in launch_args.items())
    return f'ros2 launch {pkg} {launch_file} {args}'.rstrip()


def sim(args, ctx):
    """ros2 launch riggu_gazebo sim.launch.py."""
    _sim_only(ctx, 'sim')
    world = args.world
    if not world.endswith('.sdf'):
        world = context.ROOT / 'install' / 'riggu_gazebo' / 'share' / 'riggu_gazebo' / \
            'worlds' / f'{util.valid_name(world, "world")}.sdf'
        if not world.is_file():
            util.die(f'world {args.world}: no {world} (riggu build first?)')
    util.step('simulation (Ctrl-C stops it). Next, in another terminal: riggu teleop, '
              'riggu slam, or riggu nav')
    return util.ros(_launch('riggu_gazebo', 'sim.launch.py', world=world,
                            headless=str(args.headless).lower(),
                            rviz=str(not (args.headless or args.no_rviz)).lower()), 'sim')


def slam(args, ctx):
    """slam_toolbox on the sim scan."""
    _sim_only(ctx, 'slam')
    util.step('SLAM: drive around (riggu teleop), then riggu map save <name>')
    return util.ros(_launch('riggu_navigation', 'slam.launch.py', use_sim_time='true',
                            rviz=str(not args.no_rviz).lower()), 'sim')


def nav(args, ctx):
    """navigation.launch.py with a map (or slam:=true)."""
    _sim_only(ctx, 'nav')
    launch_args = {'use_sim_time': 'true', 'rviz': str(not args.no_rviz).lower()}
    if args.slam:
        launch_args['slam'] = 'true'
    else:
        launch_args['map'] = util.resolve_map(args.map)
        util.step(f'Nav2 on {launch_args["map"]}. In RViz: 2D Pose Estimate at the robot '
                  '(the house spawn is the map origin area), then Goal Pose')
    return util.ros(_launch('riggu_navigation', 'navigation.launch.py', **launch_args), 'sim')


def explore_launch_args(args):
    """explore.launch.py arguments from the explore options (sim and robot)."""
    launch_args = {}
    if args.max_radius is not None:
        launch_args['max_radius'] = args.max_radius
    if args.bounds:
        launch_args['bounds_file'] = args.bounds
    if args.name:
        launch_args['map_name'] = util.valid_name(args.name, 'map name')
    if args.time_limit is not None:
        launch_args['time_limit'] = args.time_limit
    return launch_args


def explore(args, ctx):
    """explore.launch.py in sim (maps saved to maps/), or ~/start, ~/stop."""
    _sim_only(ctx, 'explore')
    if args.action:
        return util.ros(EXPLORE_SERVICE.format(action=args.action), 'sim')
    launch_args = {'use_sim_time': 'true', 'rviz': str(not args.no_rviz).lower(),
                   'map_dir': util.local_maps_dir(), **explore_launch_args(args)}
    util.step('exploration: once Nav2 is up, riggu explore start (another terminal). It '
              'returns to the start and saves the map into maps/ when done')
    return util.ros(_launch('riggu_exploration', 'explore.launch.py', **launch_args), 'sim')


def teleop(args, ctx):
    """Keyboard teleop into twist_mux's keyboard input (sim only, user's choice)."""
    if ctx == 'robot' or context.DEFAULT_PROFILE.get(ctx) != 'sim':
        util.die('riggu teleop drives the simulator only; on the robot drive with the pad')
    util.step('keyboard teleop -> /cmd_vel_key (twist_mux: pad > keyboard > Nav2). '
              'Keep this terminal focused; Ctrl-C quits')
    return util.ros(TELEOP.format(speed=args.speed, turn=args.turn), 'sim')


def rviz_config(name, root=None):
    """Installed .rviz path for a config name."""
    pkg, file = RVIZ[name]
    path = (root or context.ROOT) / 'install' / pkg / 'share' / pkg / 'rviz' / file
    if not path.is_file():
        util.die(f'{path} missing (riggu build first?)')
    return path


def rviz(args, ctx):
    """rviz2 with a sim config, or the model viewer."""
    _sim_only(ctx, 'rviz')
    if args.config == 'model':
        return util.ros(_launch('riggu_description', 'display.launch.py'), 'sim')
    return util.ros(f'rviz2 -d {shlex.quote(str(rviz_config(args.config)))} '
                    '--ros-args -p use_sim_time:=true', 'sim')


def map_save(args, ctx):
    """save_map.sh into maps/ (git-ignored), where riggu nav --map finds it."""
    _sim_only(ctx, 'map save')
    util.valid_name(args.name, 'map name')
    out = util.local_maps_dir()
    cmd = [str(context.ROOT / 'scripts' / 'save_map.sh'), '--dir', str(out), args.name]
    if args.force:
        cmd.insert(1, '--force')
    util.ros(shlex.join(cmd), 'sim')
    util.note(f'saved {Path(out, args.name)}.*; use it: riggu nav --map {args.name}')
    return 0
