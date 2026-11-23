"""Launch helpers shared by the robots' sim_minimal, include/<sim>_minimal and real_minimal launchers.

Every robot bringup builds its launchers from these, so the common arguments have one name, one meaning and
one default on every robot:

  sim_minimal.launch.py          sim_minimal(package, arguments)
  include/<sim>_minimal.launch.py  common_arguments(sim, ...) + the robot's module/sensor arguments
  real_minimal.launch.py         common_arguments('real', ...) + the same

Gazebo worlds load through this package's world.launch.py (gz_world), Isaac runs through isaac_sim_control.py
(isaac_actions) and MuJoCo scenes are merged by mujoco_scene.py (mujoco_scene).
"""
import importlib.util
import os
import subprocess
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIMULATORS = ('gz', 'isaac', 'mujoco')
VIEWERS = ('rerun', 'rviz', 'foxglove')

# Defaults of the arguments every robot shares (the spawn point is the rcjo2026_arena start area)
DEFAULT_WORLD = 'rcjo2026_arena'
DEFAULT_POSE = ('-6.0', '1.5', '0.0', '0.0')


# ---------------------------------------------------------------- values

def is_true(value):
    return str(value).strip().lower() in ('true', '1', 'yes')


def to_bool(value):
    """'True' / 'False', the spelling xacro and the robot.launch.py files expect."""
    return 'True' if is_true(value) else 'False'


def arg(context, name):
    return LaunchConfiguration(name).perform(context)


def arg_bool(context, name):
    return to_bool(arg(context, name))


def namespace(context):
    """robot_name, or robot_name_<robot_id> for a non-zero robot_id (multi-robot)."""
    name, robot_id = arg(context, 'robot_name'), int(arg(context, 'robot_id'))
    return name if robot_id == 0 else f'{name}_{robot_id}'


def pose(context):
    """[x, y, z, yaw] of the robot_coords_* arguments, as strings."""
    return [arg(context, f'robot_coords_{k}') for k in ('x', 'y', 'z', 'Y')]


def forward(context, names):
    """{name: value} of launch arguments passed through unchanged (booleans normalized to True / False)."""
    out = {}
    for name in names:
        value = arg(context, name)
        out[name] = to_bool(value) if value.strip().lower() in ('true', 'false', 'yes', 'no') else value
    return out


def include(package, launch_file, arguments):
    """Include <package share>/launch/<launch_file> with the given {name: value} arguments."""
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=list(arguments.items()))


def sibling(launch_file, filename):
    """Load <dir of launch_file>/<filename> as a module (e.g. a bringup's include/robot_arguments.py).

    Loaded under a name unique to its path, so two robots' files of the same name do not collide in one
    launch process.
    """
    path = os.path.join(os.path.dirname(os.path.abspath(launch_file)), filename)
    spec = importlib.util.spec_from_file_location('_sim_launch_' + path.replace(os.sep, '_').replace('.', '_'),
                                                  path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def robot_launch(context, package, simulator, names, extra=None):
    """Include <package>/launch/robot.launch.py for simulator (gz | isaac | mujoco | none = real hardware):
    namespace, spawn pose (simulators only) and the launch arguments in names, plus extra {name: value}."""
    arguments = {'robot_name': namespace(context), 'simulator': simulator}
    if simulator != 'none':
        arguments.update(zip(('robot_coords_x', 'robot_coords_y', 'robot_coords_z', 'robot_coords_Y'),
                             pose(context)))
    arguments.update(forward(context, names))
    arguments.update(extra or {})
    return include(package, 'robot.launch.py', arguments)


# ---------------------------------------------------------------- arguments

def common_arguments(sim, robot_name, enable_tf_prefix, robot_coords_z=DEFAULT_POSE[2]):
    """DeclareLaunchArguments every robot's <sim>_minimal (sim in SIMULATORS) or real_minimal ('real') has.

    enable_tf_prefix and robot_coords_z are per robot; every other default is shared.
    """
    args = [
        DeclareLaunchArgument('robot_name', default_value=robot_name,
                              description='Robot model (and namespace when robot_id is 0)'),
        DeclareLaunchArgument('robot_id', default_value='0',
                              description='Non-zero appends _<id> to the namespace (multi-robot)'),
    ]
    if sim != 'real':
        x, y, _, yaw = DEFAULT_POSE
        args += [
            DeclareLaunchArgument('world_model', default_value=DEFAULT_WORLD, description=WORLD_HELP),
            DeclareLaunchArgument('world_closed', default_value='false',
                                  description='Closed variant of the arena: 2.5 m walls + ceiling + '
                                              'per-room lights (ignored by worlds without one)'),
            DeclareLaunchArgument('robot_coords_x', default_value=x, description='Spawn x [m]'),
            DeclareLaunchArgument('robot_coords_y', default_value=y, description='Spawn y [m]'),
            DeclareLaunchArgument('robot_coords_z', default_value=robot_coords_z, description='Spawn z [m]'),
            DeclareLaunchArgument('robot_coords_Y', default_value=yaw, description='Spawn yaw [rad]'),
        ]
    if sim in ('gz', 'mujoco'):
        args.append(DeclareLaunchArgument(
            'headless', default_value='false',
            description='No GUI (gz: headless rendering, mujoco: no Simulate window)'))
    if sim in ('isaac', 'mujoco'):
        # Isaac runs on the HOST and opens these paths itself; the README's ~/colcon_ws symlink on the
        # host makes the container's ~/colcon_ws/src/... paths resolve there too.
        args.append(DeclareLaunchArgument(
            'asset_root', default_value='',
            description='Directory holding usd/ and mjcf/. Empty = $SOBITS_SIM_ASSET_ROOT, else the '
                        'sobits_sim_worlds source export/ directory'))
    if sim == 'isaac':
        args += [
            DeclareLaunchArgument('robot_usd', default_value='',
                                  description='Robot USD. Empty = <asset_root>/usd/robots/<robot_name>/'
                                              '<robot_name>.usd'),
            DeclareLaunchArgument('spawn_only', default_value='false',
                                  description='Skip load-world (the world is already open in the Isaac GUI)'),
            DeclareLaunchArgument('wait_timeout', default_value='120',
                                  description='Seconds to wait for the Isaac simulation_interfaces services'),
        ]
    args += [
        DeclareLaunchArgument('enable_viz', default_value='',
                              description='Viewer to start: rerun, rviz, foxglove, or empty for none'),
        DeclareLaunchArgument('enable_tf_prefix', default_value=enable_tf_prefix,
                              description='Prefix TF frames with <robot_name>/'),
    ]
    return args


WORLD_HELP = ('World: rcjo2026_arena, rcw2026_arena, rcjo2025_arena, precomp2025_arena, empty, ... '
              '(gz also wrs, small_house), or an absolute world file (gz .sdf/.world, isaac .usd/.usda, '
              'mujoco .xml)')


# ---------------------------------------------------------------- sim_minimal facade

def _declared(path, context):
    """[(name, default, description)] of the arguments a launch file declares, in order."""
    spec = importlib.util.spec_from_file_location('_sim_minimal_' + path.replace(os.sep, '_').replace('.', '_'),
                                                  path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return [(a.name, ''.join(sub.perform(context) for sub in a.default_value or []), a.description)
            for a in module.generate_launch_description().get_launch_arguments()]


def sim_minimal(package, simulators=SIMULATORS, extra=None):
    """LaunchDescription of a robot's sim_minimal.launch.py: one command for every simulator.

    simulator:=<sim> includes <package>/launch/include/<sim>_minimal.launch.py. The arguments are the union of
    those launchers' own, so they are declared once, there. Each launcher gets the ones it declares; a value
    left empty becomes that launcher's default (shown as the default here when all launchers agree).
    extra: {name: (default, description, resolve)} for a value that depends on the simulator, with
    resolve(simulator, value) -> the value passed on (e.g. sobit_home's hand_cam_pose:=auto).
    """
    def path(sim):
        return os.path.join(get_package_share_directory(package), 'launch', 'include', f'{sim}_minimal.launch.py')

    context = LaunchContext()
    union = {}  # name -> (description, {sim: default})
    for sim in simulators:
        for name, default, description in _declared(path(sim), context):
            union.setdefault(name, (description, {}))[1][sim] = default
    extra = extra or {}
    arguments = []
    for name, (description, defaults) in union.items():
        if name in extra:
            default, description, _ = extra[name]
        else:
            default = next(iter(defaults.values())) if len(set(defaults.values())) == 1 else ''
            if len(defaults) < len(simulators):
                description = f"{description or ''} [{' / '.join(defaults)} only]".strip()
        arguments.append(DeclareLaunchArgument(name, default_value=default, description=description or ''))

    def launch_setup(context, *args, **kwargs):
        simulator = arg(context, 'simulator').strip().lower()
        forwarded = []
        for name, default, _ in _declared(path(simulator), context):
            value = arg(context, name) or default
            if name in extra:
                value = extra[name][2](simulator, value)
            forwarded.append((name, value))
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(path(simulator)),
                                         launch_arguments=forwarded)]

    return LaunchDescription([
        DeclareLaunchArgument('simulator', default_value='gz', choices=list(simulators),
                              description='Simulator to run: ' + ' | '.join(simulators)),
        *arguments,
        OpaqueFunction(function=launch_setup),
    ])


# ---------------------------------------------------------------- viewer

def viewer(context, robot_name, use_sim_time, rviz_config=None):
    """Action of the enable_viz viewer (sobits_viz_<choice> with config/<robot_name>), or [] when empty.

    A robot without a sobits_viz config can still get enable_viz:=rviz through its own rviz_config file.
    """
    choice = arg(context, 'enable_viz').strip().lower()
    if not choice:
        return []
    if choice not in VIEWERS:
        raise RuntimeError(f"enable_viz must be {', '.join(VIEWERS)} or empty, not '{choice}'")
    package = f'sobits_viz_{choice}'
    try:
        has_config = os.path.isdir(os.path.join(get_package_share_directory(package), 'config', robot_name))
    except PackageNotFoundError:
        has_config = False
    if has_config:
        return [include(package, f'{choice}.launch.py', {
            'robot_name': robot_name,
            'use_sim_time': 'true' if use_sim_time else 'false',
            'enable_tf_prefix': arg_bool(context, 'enable_tf_prefix'),
        })]
    if choice == 'rviz' and rviz_config:
        return [Node(package='rviz2', executable='rviz2', output='screen', arguments=['-d', rviz_config],
                     parameters=[{'use_sim_time': use_sim_time}])]
    raise RuntimeError(f"enable_viz:={choice}: {package} has no config for {robot_name}")


# ---------------------------------------------------------------- Gazebo

def gz_world(context, empty_world=None):
    """Include world.launch.py for world_model / world_closed / headless (world resolution, xacro expansion,
    GZ_SIM_RESOURCE_PATH and the /world/<name>/* service bridge live there).

    empty_world: the robot's own world file for world_model:=empty (e.g. its physics step). An unknown
    world_model is an error here rather than world.launch.py's silent fallback to the empty world.
    """
    world = arg(context, 'world_model')
    if world == 'empty' and empty_world:
        world = empty_world
    elif not os.path.isabs(world):
        share = get_package_share_directory('sobits_sim_worlds')
        sys.path.insert(0, os.path.join(share, 'scripts'))
        from launch_utils import EXTERNAL_WORLDS
        worlds = sorted({f.split('.')[0] for f in os.listdir(os.path.join(share, 'worlds'))})
        if world not in EXTERNAL_WORLDS and world.split('.')[0] not in worlds:
            raise RuntimeError(f"world_model:={world} is not a world of sobits_sim_worlds "
                               f"({', '.join(worlds)}) nor {', '.join(sorted(EXTERNAL_WORLDS))}")
    return include('sobits_sim_worlds', 'world.launch.py', {
        'world': world,
        'closed': arg_bool(context, 'world_closed'),
        'headless': arg_bool(context, 'headless'),
    })


def gz_clock_tf_bridge():
    return Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )


# ---------------------------------------------------------------- exported assets (Isaac, MuJoCo)

def source_dir():
    """sobits_sim_worlds source dir: export/ and scripts/ are not installed, symlink-install links
    package.xml back to the source package."""
    pkg_xml = os.path.join(get_package_share_directory('sobits_sim_worlds'), 'package.xml')
    return os.path.dirname(os.path.realpath(pkg_xml))


def asset_root(context, fmt):
    """Directory holding <fmt>/ (usd or mjcf): asset_root, else $SOBITS_SIM_ASSET_ROOT, else export/."""
    root = arg(context, 'asset_root') or os.environ.get('SOBITS_SIM_ASSET_ROOT', '')
    root = os.path.abspath(os.path.expanduser(root or os.path.join(source_dir(), 'export')))
    if not os.path.isdir(os.path.join(root, fmt)):
        raise RuntimeError(f"No {fmt}/ directory under '{root}'. Pass asset_root:=<dir containing {fmt}/> "
                           'or set SOBITS_SIM_ASSET_ROOT.')
    return root


def world_asset(context, root, fmt):
    """Path of world_model (+ _closed with world_closed) under root/<fmt>, or world_model if absolute."""
    world = arg(context, 'world_model')
    if os.path.isabs(world):
        return world
    name = world + ('_closed' if is_true(arg(context, 'world_closed')) else '')
    if fmt == 'usd':
        return os.path.join(root, 'usd', f'{name}.usda')
    return os.path.join(root, 'mjcf', name, f'{name}.xml')


def require_files(*paths, what='asset'):
    for path in paths:
        if not os.path.isfile(path):
            raise RuntimeError(f"{what} not found: '{path}'")


# ---------------------------------------------------------------- Isaac

def isaac_sim_control(*args):
    return ExecuteProcess(cmd=['ros2', 'run', 'sobits_sim_worlds', 'isaac_sim_control.py', *args],
                          output='screen')


def _then(target, next_actions, step):
    """Run next_actions after target exits 0; on any other exit stop the whole launch."""
    def on_exit(event, context):
        if event.returncode == 0:
            return next_actions
        return [
            LogInfo(msg=f'[isaac_minimal] {step} failed (exit {event.returncode}); '
                        'is Isaac Sim running with simulation_interfaces? Stopping.'),
            EmitEvent(event=Shutdown(reason=f'isaac_sim_control {step} failed')),
        ]
    return RegisterEventHandler(OnProcessExit(target_action=target, on_exit=on_exit))


def isaac_actions(context, world_path, robot_usd, graphs_off, ros_side):
    """wait -> load-world -> stop -> graphs-off -> spawn -> play -> ros_side, each step only on a clean exit
    of the previous. The world is always reloaded: a deleted robot leaves its sensor writers and
    controller_manager behind in Isaac, so a fresh stage is the only clean way to respawn (spawn_only skips
    it). graphs_off: sensor graphs of the robot USD to deactivate (disabled sensors are then neither rendered
    nor published, like Gazebo without the sensor)."""
    spawn_only = is_true(arg(context, 'spawn_only'))
    require_files(*([] if spawn_only else [world_path]), robot_usd, what='Isaac asset')
    wait = isaac_sim_control('wait', '--timeout', arg(context, 'wait_timeout'))
    load_world = isaac_sim_control('load-world', world_path)
    stop = isaac_sim_control('state', 'stop')
    graphs = isaac_sim_control('graphs-off', *graphs_off)
    spawn = isaac_sim_control('spawn', namespace(context), robot_usd, '--pose', *pose(context),
                              '--allow-renaming')
    play = isaac_sim_control('state', 'play')

    actions = [wait]
    if spawn_only:
        actions.append(_then(wait, [stop], 'wait'))
    else:
        actions += [_then(wait, [load_world], 'wait'), _then(load_world, [stop], 'load-world')]
    actions += [_then(stop, [graphs], 'state stop'),
                _then(graphs, [spawn], 'graphs-off'),
                _then(spawn, [play], 'spawn'),
                _then(play, ros_side, 'state play')]
    return actions


def camera_graphs(context, camera, color_arg, depth_arg):
    """Isaac graphs of one RGB-D camera to switch off for its disabled color / depth flags."""
    color_off, depth_off = not is_true(arg(context, color_arg)), not is_true(arg(context, depth_arg))
    graph = f'ROS2_Camera_{camera}'
    if color_off and depth_off:
        return [graph]
    if color_off:
        return [f'{graph}/{n}' for n in ('HelperRGB', 'HelperCompressed', 'InfoRGB')]
    if depth_off:
        return [f'{graph}/{n}' for n in ('HelperDepth', 'HelperPCL', 'InfoDepth')]
    return []


# ---------------------------------------------------------------- MuJoCo

def mujoco_scene(context, robot_name):
    """Merge the world_model MJCF and the robot MJCF into one scene file next to the world; returns its path."""
    root = asset_root(context, 'mjcf')
    world_path = world_asset(context, root, 'mjcf')
    robot_xml = os.path.join(root, 'mjcf', 'robots', robot_name, f'{robot_name}.xml')
    require_files(world_path, robot_xml, what='MuJoCo asset')
    out_path = os.path.join(os.path.dirname(world_path), f'scene_{namespace(context)}.xml')
    script = os.path.join(source_dir(), 'scripts', 'mujoco_scene.py')
    cmd = ['python3', script, '--world', world_path, '--robot', robot_xml,
           '--pose', *pose(context), '--out', out_path]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True)
    except OSError as e:
        raise RuntimeError(f'[mujoco_minimal] cannot run {script}: {e}')
    if result.returncode != 0:
        raise RuntimeError(
            f'[mujoco_minimal] scene build failed (exit {result.returncode}): {" ".join(cmd)}\n'
            f'{result.stderr.strip() or result.stdout.strip()}')
    lines = result.stdout.strip().splitlines()
    scene = lines[-1].strip() if lines else out_path
    require_files(scene, what='MuJoCo scene')
    return scene
