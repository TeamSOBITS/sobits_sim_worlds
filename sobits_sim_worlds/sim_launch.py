"""Launchers shared by the robot bringups, so every robot has the same launch arguments and behaviour.

A robot describes itself in <robot>_bringup/launch/include/robot_arguments.py:

  ROBOT_NAME              e.g. 'sobit_home'; the bringup package is <ROBOT_NAME>_bringup
  ENABLE_TF_PREFIX        default of enable_tf_prefix ('true' / 'false')
  module_arguments(sim)   its module / sensor DeclareLaunchArguments for sim in gz | isaac | mujoco | real
  optional:
  ROBOT_COORDS_Z          spawn height default (else DEFAULT_POSE)
  EMPTY_WORLD             (package, path) of its own world for world_model:=empty in Gazebo

and its launch files are one call each:

  sim_minimal.launch.py             sim_minimal(robot)        simulator:=<sim> includes the one below
  include/gz_minimal.launch.py      gz_minimal(robot)         world.launch.py + robot.launch.py
  include/isaac_minimal.launch.py   isaac_minimal(robot, graphs_off[, robot_usd])
  include/mujoco_minimal.launch.py  mujoco_minimal(robot)     mujoco_scene.py + robot.launch.py
                                                              [+ mujoco_sim_server.py]
  real_minimal.launch.py            real_minimal(robot)       robot.launch.py simulator:=none

where robot = sibling(__file__, 'robot_arguments.py').
"""
import importlib.util
import os
import re
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sobits_sim_worlds.mujoco import entities as _mujoco_entities
from sobits_sim_worlds.mujoco import plugins as _mujoco_plugins
from sobits_sim_worlds.mujoco import scene as _mujoco_scene
from sobits_sim_worlds.launch_utils import is_true  # noqa: F401  (bringups use sim_launch.is_true)
from sobits_sim_worlds.assets import layout
from sobits_sim_worlds.worldgen import compose
from sobits_sim_worlds.worldgen import layout as world_layout

SIMULATORS = ('gz', 'isaac', 'mujoco')
VIEWERS = ('rerun', 'rviz', 'foxglove')

# Defaults of the arguments every robot shares (the spawn point is the rcjo2026_arena start area)
DEFAULT_WORLD = 'rcjo2026_arena'
POSE_ARGS = ('robot_coords_x', 'robot_coords_y', 'robot_coords_z', 'robot_coords_Y')
DEFAULT_POSE = ('-6.0', '1.5', '0.0', '0.0')
WORLD_HELP = ('World: rcjo2026_arena, rcw2026_arena, rcjo2025_arena, precomp2025_arena, empty, ... '
              '(gz also wrs, small_house), or an absolute world file (gz .sdf/.world, isaac .usd/.usda, '
              'mujoco .xml)')


# ---------------------------------------------------------------- values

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
    return [arg(context, name) for name in POSE_ARGS]


def include(package, launch_file, arguments):
    """Include <package share>/launch/<launch_file> with the given {name: value} arguments."""
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=list(arguments.items()))


_modules = {}


def sibling(launch_file, filename):
    """Load <dir of launch_file>/<filename> (e.g. a bringup's include/robot_arguments.py) as a module, once
    per path and under a name unique to it, so two robots' files of the same name do not collide."""
    path = os.path.join(os.path.dirname(os.path.abspath(launch_file)), filename)
    if path not in _modules:
        spec = importlib.util.spec_from_file_location('_robot_' + path.replace(os.sep, '_').replace('.', '_'),
                                                      path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        _modules[path] = module
    return _modules[path]


def _package(robot):
    return f'{robot.ROBOT_NAME}_bringup'


# ---------------------------------------------------------------- arguments

def common_arguments(sim, robot):
    """DeclareLaunchArguments every robot's <sim>_minimal (sim in SIMULATORS) or real_minimal ('real') has."""
    args = [
        DeclareLaunchArgument('robot_name', default_value=robot.ROBOT_NAME,
                              description='Robot model (and namespace when robot_id is 0)'),
        DeclareLaunchArgument('robot_id', default_value='0',
                              description='Non-zero appends _<id> to the namespace (multi-robot)'),
    ]
    if sim != 'real':
        defaults = list(DEFAULT_POSE)
        defaults[2] = getattr(robot, 'ROBOT_COORDS_Z', defaults[2])
        args += [
            DeclareLaunchArgument('world_model', default_value=DEFAULT_WORLD, description=WORLD_HELP),
            DeclareLaunchArgument('world_task', default_value='', description="Task whose objects the world starts with: config/tasks/<task>.yaml, <package>/<task> (that package's config/tasks) or a task file; empty = furniture only (a world reset spawns its task's objects itself)."),
            DeclareLaunchArgument('world_closed', default_value='false',
                                  description='Closed variant of the arena: 2.5 m walls + ceiling + '
                                              'per-room lights (ignored by worlds without one)'),
            *[DeclareLaunchArgument(name, default_value=default, description=f'Spawn {axis}')
              for name, default, axis in zip(POSE_ARGS, defaults, ('x [m]', 'y [m]', 'z [m]', 'yaw [rad]'))],
        ]
    if sim in ('gz', 'mujoco'):
        args.append(DeclareLaunchArgument(
            'headless', default_value='false',
            description='No GUI (gz: headless rendering, mujoco: no Simulate window)'))
    if sim == 'gz':
        args.append(DeclareLaunchArgument(
            'paused', default_value='false',
            description='Pause the simulation once gzserver answers (simulation_interfaces; '
                        'sobits_sim_worlds sim_state.py play resumes it)'))
        args.append(DeclareLaunchArgument(
            'world_args', default_value='',
            description='More xacro args for the world, space separated name:=value '
                        '(e.g. "person_sofa:=owada_sitting" for rcw2026_hri)'))
    if sim in ('isaac', 'mujoco'):
        # Isaac runs on the HOST and opens these paths itself; the README's ~/colcon_ws symlink on the
        # host makes the container's ~/colcon_ws/src/... paths resolve there too.
        args.append(DeclareLaunchArgument(
            'asset_root', default_value='',
            description='Directory holding usd/ and mjcf/. Empty = $SOBITS_SIM_ASSET_ROOT, else the '
                        'sobits_sim_worlds source export/ directory'))
    if sim == 'mujoco':
        args += [
            DeclareLaunchArgument('scene_objects', default_value='',
                                  description='Pool objects compiled into the scene, "ENTITY=MODEL ..." (MODEL from '
                                              '<asset_root>/mjcf/models): parked until spawned (ADR 0002)'),
            DeclareLaunchArgument('sim_server', default_value='false',
                                  description='true: run mujoco_sim_server.py, simulation_interfaces (spawn / '
                                              'delete / move / reset) for the scene\'s free bodies and pool objects; '
                                              'yubi: the same with the YUBI eval extras (--yubi)'),
        ]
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
        DeclareLaunchArgument('enable_tf_prefix', default_value=robot.ENABLE_TF_PREFIX,
                              description='Prefix TF frames with <robot_name>/'),
    ]
    return args


def _arguments(sim, robot):
    return common_arguments(sim, robot) + robot.module_arguments(sim)


def _launch(sim, robot, setup):
    return LaunchDescription([*_arguments(sim, robot), OpaqueFunction(function=setup)])


# ---------------------------------------------------------------- robot.launch.py and viewer

def robot_launch(context, robot, sim, extra=None):
    """Include the robot's robot.launch.py for sim (real = simulator:=none) with its module arguments,
    the namespace, the spawn pose (simulators only) and extra {name: value}."""
    arguments = {'robot_name': namespace(context), 'simulator': 'none' if sim == 'real' else sim}
    if sim != 'real':
        arguments.update(zip(POSE_ARGS, pose(context)))
    arguments.update({a.name: arg(context, a.name) for a in robot.module_arguments(sim)})
    arguments.update(extra or {})
    return include(_package(robot), 'robot.launch.py', arguments)


def viewer(context, robot, sim):
    """Action of the enable_viz viewer (sobits_viz_<choice> with its config/<robot_name>), or [] when empty."""
    choice = arg(context, 'enable_viz').strip().lower()
    if not choice:
        return []
    if choice not in VIEWERS:
        raise RuntimeError(f"enable_viz must be {', '.join(VIEWERS)} or empty, not '{choice}'")
    package = f'sobits_viz_{choice}'
    try:
        config_dir = os.path.join(get_package_share_directory(package), 'config', robot.ROBOT_NAME)
    except PackageNotFoundError:
        raise RuntimeError(f'enable_viz:={choice}: {package} is not installed')
    if not os.path.isdir(config_dir):
        raise RuntimeError(f'enable_viz:={choice}: {package} has no config for {robot.ROBOT_NAME}')
    return [include(package, f'{choice}.launch.py', {
        'robot_name': robot.ROBOT_NAME,
        'use_sim_time': 'false' if sim == 'real' else 'true',
        'enable_tf_prefix': arg_bool(context, 'enable_tf_prefix'),
    })]


# ---------------------------------------------------------------- sim_minimal / real_minimal

def sim_minimal(robot, simulators=None):
    """LaunchDescription of a robot's sim_minimal.launch.py: simulator:=<sim> includes its
    include/<sim>_minimal.launch.py. simulators defaults to the ones the bringup has a launcher for.

    The arguments are the union of those launchers'; each gets the ones it declares. A value left empty
    becomes that launcher's default (shown as the default here when all launchers agree).
    """
    include_dir = os.path.join(get_package_share_directory(_package(robot)), 'launch', 'include')
    simulators = simulators or [s for s in SIMULATORS
                                if os.path.isfile(os.path.join(include_dir, f'{s}_minimal.launch.py'))]
    declared = {sim: {a.name: a for a in _arguments(sim, robot)} for sim in simulators}

    def default(a):
        return ''.join(getattr(sub, 'text', '') for sub in a.default_value or [])

    union = {}
    for sim in simulators:
        for name, a in declared[sim].items():
            union.setdefault(name, []).append((sim, a))
    arguments = []
    for name, per_sim in union.items():
        defaults = {sim: default(a) for sim, a in per_sim}
        description = per_sim[0][1].description
        if len(per_sim) < len(simulators):
            description = f"{description} [{' / '.join(defaults)} only]"
        if len(set(defaults.values())) > 1:
            description += ' [default: ' + ', '.join(f'{sim} {d}' for sim, d in defaults.items()) + ']'
        arguments.append(DeclareLaunchArgument(
            name, default_value=next(iter(defaults.values())) if len(set(defaults.values())) == 1 else '',
            description=description))

    def launch_setup(context, *args, **kwargs):
        simulator = arg(context, 'simulator').strip().lower()
        forwarded = [(name, arg(context, name) or default(a)) for name, a in declared[simulator].items()]
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(include_dir, f'{simulator}_minimal.launch.py')),
            launch_arguments=forwarded)]

    return LaunchDescription([
        DeclareLaunchArgument('simulator', default_value='gz', choices=list(simulators),
                              description='Simulator to run: ' + ' | '.join(simulators)),
        *arguments,
        OpaqueFunction(function=launch_setup),
    ])


def real_minimal(robot):
    """The real robot: robot.launch.py with the hardware drivers."""
    return _launch('real', robot, lambda context: [robot_launch(context, robot, 'real'),
                                                   *viewer(context, robot, 'real')])


# ---------------------------------------------------------------- Gazebo

def _ros2_control_joints(root):
    """{joint: initial position} of the joints listed in the <ros2_control> blocks of a URDF root."""
    joints = {}
    for rc in root.iter('ros2_control'):
        for j in rc.findall('joint'):
            value = 0.0
            for p in j.iter('param'):
                if p.get('name') == 'initial_value':
                    try:
                        value = float((p.text or '').strip())
                    except ValueError:
                        pass
            joints[j.get('name')] = value
    return joints


def _disabled_joints(full, reduced):
    """{joint element: home position} of the joints movable in full but not in robot_description (reduced).

    The home position is the joint's ros2_control initial_value; a mimic joint follows its master; others 0.
    """
    kept = {j.get('name') for j in reduced.findall('joint') if j.get('type') != 'fixed'}
    initial = _ros2_control_joints(full)
    out = {}
    for j in full.findall('joint'):
        if j.get('type') == 'fixed' or j.get('name') in kept:
            continue
        mimic = j.find('mimic')
        if j.get('name') not in initial and mimic is not None:
            value = (float(mimic.get('multiplier', 1)) * initial.get(mimic.get('joint'), 0.0)
                     + float(mimic.get('offset', 0)))
        else:
            value = initial.get(j.get('name'), 0.0)
        out[j] = value
    return out


def gz_full_model(full_urdf, robot_description):
    """Spawn file for Gazebo: the robot with every module, while ros2_control (which reads robot_description
    from robot_state_publisher) and Gazebo's joint state publisher see only the enabled modules.

    A disabled module thus stays in the world for collisions but has no controller and no joint states; its
    sensors follow their own enable flags. Its joints are held at their home position (ros2_control
    initial_value) by Gazebo's own JointPositionController. Returns the path of the written URDF (it is too
    long for a command-line argument).
    """
    import tempfile
    import xml.etree.ElementTree as ET
    full = ET.fromstring(full_urdf)
    reduced = ET.fromstring(robot_description)
    # Gazebo's own joint state publisher (bridged by some bringups) reports only robot_description's joints
    movable = [j.get('name') for j in reduced.findall('joint') if j.get('type') != 'fixed']
    for plugin in full.iter('plugin'):
        if plugin.get('name') == 'gz::sim::systems::JointStatePublisher' and plugin.find('joint_name') is None:
            for joint in movable:
                ET.SubElement(plugin, 'joint_name').text = joint
    enabled = _ros2_control_joints(reduced)
    for joint, initial in _ros2_control_joints(full).items():
        if joint in enabled:
            continue
        gz = ET.SubElement(full, 'gazebo')
        plugin = ET.SubElement(gz, 'plugin', filename='gz-sim-joint-position-controller-system',
                               name='gz::sim::systems::JointPositionController')
        for tag, value in (('joint_name', joint), ('initial_position', initial),
                           ('use_velocity_commands', 'true'), ('p_gain', 5.0), ('cmd_max', 1.0), ('cmd_min', -1.0),
                           ('topic', f'held/{joint}')):
            ET.SubElement(plugin, tag).text = str(value)
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', prefix='gz_full_', delete=False) as f:
        f.write(ET.tostring(full, encoding='unicode'))
    return f.name


def _rpy_to_matrix(r, p, y):
    import math
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _matrix_to_rpy(m):
    import math
    return (math.atan2(m[2][1], m[2][2]), math.atan2(-m[2][0], math.hypot(m[2][1], m[2][2])),
            math.atan2(m[1][0], m[0][0]))


def _axis_angle_to_matrix(axis, angle):
    import math
    n = math.sqrt(sum(a * a for a in axis)) or 1.0
    x, y, z = (a / n for a in axis)
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _freeze(joint, value):
    """Turn a movable URDF joint into a fixed one at value: origin = origin * motion(axis, value)."""
    import xml.etree.ElementTree as ET
    origin = joint.find('origin')
    if origin is None:
        origin = ET.SubElement(joint, 'origin')
    xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
    rot = _rpy_to_matrix(*[float(v) for v in origin.get('rpy', '0 0 0').split()])
    axis_el = joint.find('axis')
    axis = [float(v) for v in axis_el.get('xyz', '1 0 0').split()] if axis_el is not None else [1.0, 0.0, 0.0]
    if joint.get('type') == 'prismatic':
        xyz = [xyz[i] + value * sum(rot[i][k] * axis[k] for k in range(3)) for i in range(3)]
    else:  # revolute / continuous
        rot = _matmul(rot, _axis_angle_to_matrix(axis, value))
    origin.set('xyz', ' '.join('%.9g' % v for v in xyz))
    origin.set('rpy', ' '.join('%.9g' % v for v in _matrix_to_rpy(rot)))
    for tag in ('axis', 'limit', 'mimic', 'dynamics', 'safety_controller', 'calibration'):
        for el in joint.findall(tag):
            joint.remove(el)
    joint.set('type', 'fixed')


def frozen_description(full_urdf, robot_description):
    """robot_description for simulation: the full robot, with each disabled module's joints fixed at their
    home position (as the simulator holds them) and only the enabled modules' <ros2_control> blocks.

    robot_state_publisher thus publishes every frame (a disabled module's sensors keep a TF tree) while
    ros2_control and the joint states cover only the enabled modules.
    """
    import xml.etree.ElementTree as ET
    full = ET.fromstring(full_urdf)
    reduced = ET.fromstring(robot_description)
    for joint, value in _disabled_joints(full, reduced).items():
        _freeze(joint, value)
    for rc in full.findall('ros2_control'):
        full.remove(rc)
    full.extend(reduced.findall('ros2_control'))
    return ET.tostring(full, encoding='unicode')


def gz_minimal(robot):
    """Gazebo: the world through world.launch.py (world resolution, xacro expansion, GZ_SIM_RESOURCE_PATH, ros_gz_sim
    gzserver serving simulation_interfaces under /gzserver), the /clock and /tf bridge, then robot.launch.py."""
    def setup(context):
        world = arg(context, 'world_model')
        if world == 'empty' and hasattr(robot, 'EMPTY_WORLD'):
            package, path = robot.EMPTY_WORLD
            world = os.path.join(get_package_share_directory(package), path)
        return [
            include('sobits_sim_worlds', 'world.launch.py', {
                'world': world,
                'closed': arg(context, 'world_closed'),
                'task': arg(context, 'world_task'),
                'headless': arg(context, 'headless'),
                'paused': arg(context, 'paused'),
                'world_args': arg(context, 'world_args'),
            }),
            Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
                 parameters=[{'use_sim_time': True}]),
            robot_launch(context, robot, 'gz'),
            *viewer(context, robot, 'gz'),
        ]
    return _launch('gz', robot, setup)


# ---------------------------------------------------------------- exported assets (Isaac, MuJoCo)

def asset_root(context, fmt):
    """Directory holding <fmt>/ (usd or mjcf): asset_root, else $SOBITS_SIM_ASSET_ROOT, else export/."""
    root = arg(context, 'asset_root') or os.environ.get('SOBITS_SIM_ASSET_ROOT', '') or str(layout.EXPORT_DIR)
    root = os.path.abspath(os.path.expanduser(root))
    if not os.path.isdir(os.path.join(root, fmt)):
        raise RuntimeError(f"No {fmt}/ directory under '{root}'. Pass asset_root:=<dir containing {fmt}/> "
                           'or set SOBITS_SIM_ASSET_ROOT.')
    return root


def world_asset(context, root, fmt):
    """Path of world_model (+ _closed with world_closed) in root, or world_model if absolute. A world layout
    (config/worlds, ADR 0006) is composed now from root's exported shell and models, so a layout edit needs no
    re-export; root without the shell (an export of full worlds) keeps its world file."""
    world = arg(context, 'world_model')
    if os.path.isabs(world):
        return world
    closed = is_true(arg(context, 'world_closed'))
    task = arg(context, 'world_task')
    if task and not world_layout.exists(world):
        raise RuntimeError(f"world_task '{task}' needs a world layout (config/worlds); '{world}' is not one")
    if world_layout.exists(world):
        lay = world_layout.load(world)
        if compose.shell_path(fmt, lay, closed, root).is_file():
            if task:  # the world plus the task's objects, written beside the world's own file
                from sobits_sim_worlds.scene import spec
                spec.add_to_world(lay, task)
                tag = world_layout.variant(lay, closed)[1] + '__' + re.sub(r'[^A-Za-z0-9_]+', '_', task)
                return str(compose.world(fmt, lay, closed, root, out=Path(root) / layout.world_file(fmt, tag)))
            return str(compose.world(fmt, lay, closed, root))
        if task:
            raise RuntimeError(f"world_task '{task}': the shell of '{world}' is not exported under '{root}'")
        world = world_layout.variant(lay, closed)[1]
        closed = False
        if not os.path.isfile(os.path.join(root, layout.world_file(fmt, world))):
            raise RuntimeError(f"world '{arg(context, 'world_model')}': neither its shell "
                               f"({compose.shell_path(fmt, lay, is_true(arg(context, 'world_closed')), root)}) "
                               f"nor a full world export under '{root}'. Run export_sim_formats.py or "
                               'download_sim_assets.')
    name = world + ('_closed' if closed else '')
    return os.path.join(root, layout.world_file(fmt, name))


def robot_asset(context, root, fmt):
    """Path of the robot_name's exported file in root."""
    return os.path.join(root, layout.robot_file(fmt, arg(context, 'robot_name')))


def require_files(*paths, what='asset'):
    for path in paths:
        if not os.path.isfile(path):
            raise RuntimeError(f"{what} not found: '{path}'")


# ---------------------------------------------------------------- Isaac

def isaac_sim_control(*args):
    """scripts/isaac_sim_control.py run directly (not through `ros2 run`, which costs a second of start-up)."""
    script = os.path.join(get_package_prefix('sobits_sim_worlds'), 'lib', 'sobits_sim_worlds', 'isaac_sim_control.py')
    return ExecuteProcess(cmd=[script, *args], output='screen')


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


def isaac_minimal(robot, graphs_off, robot_usd=None):
    """Isaac Sim (running on the host with simulation_interfaces): isaac_sim_control.py bringup (wait ->
    load-world -> graphs-off -> spawn -> play, in one process), then robot.launch.py on its clean exit.

    The world is always reloaded: a deleted robot leaves its sensor writers and controller_manager behind in
    Isaac, so a fresh stage is the only clean way to respawn (spawn_only skips it). graphs_off(context): the
    robot USD's sensor graphs to deactivate for its disabled flags, so they are neither rendered nor
    published, like Gazebo without the sensor. robot_usd(context, root): the robot USD when robot_usd is
    empty (default: the exported robot).
    """
    def setup(context):
        root = asset_root(context, 'usd')
        world_path = world_asset(context, root, 'usd')
        usd = arg(context, 'robot_usd') or (robot_usd or (lambda c, r: robot_asset(c, r, 'usd')))(context, root)
        spawn_only = is_true(arg(context, 'spawn_only'))
        require_files(*([] if spawn_only else [world_path]), usd, what='Isaac asset')

        bringup = isaac_sim_control(
            'bringup', namespace(context), usd, '--pose', *pose(context), '--allow-renaming',
            '--wait-timeout', arg(context, 'wait_timeout'),
            *([] if spawn_only else ['--world', world_path]), '--graphs-off', *graphs_off(context))
        ros_side = [robot_launch(context, robot, 'isaac'), *viewer(context, robot, 'isaac')]
        return [bringup, _then(bringup, ros_side, 'bringup')]
    return _launch('isaac', robot, setup)


# ---------------------------------------------------------------- MuJoCo

def mujoco_minimal(robot):
    """MuJoCo: the world_model MJCF and the robot MJCF (plus the scene_objects pool) merged at the spawn pose into
    scene_<namespace>.xml next to the world, run by robot.launch.py's mujoco_ros2_control. With free bodies in the
    scene or sim_server:=true, the robot's plugins YAML gets a free_joints publisher for them
    (scene_<namespace>_plugins.yaml); sim_server:=true (or yubi, with --yubi) also runs mujoco_sim_server.py."""
    def setup(context):
        root = asset_root(context, 'mjcf')
        world_path, robot_xml = world_asset(context, root, 'mjcf'), robot_asset(context, root, 'mjcf')
        require_files(world_path, robot_xml, what='MuJoCo asset')
        ns = namespace(context)
        objects = _mujoco_scene.parse_objects([arg(context, 'scene_objects')])
        try:
            scene = _mujoco_scene.write(world_path, robot_xml, pose(context), name=ns, objects=objects,
                                        models_dir=os.path.join(root, 'mjcf', 'models'))
        except (Exception, SystemExit) as e:  # malformed MJCF: report which files, not a bare traceback
            raise RuntimeError(f'[mujoco_minimal] scene build failed for {world_path} + {robot_xml}: {e}')
        extra = {'mujoco_model': scene, 'mujoco_headless': arg_bool(context, 'headless')}
        server_mode = arg(context, 'sim_server').strip().lower()
        yubi = server_mode == 'yubi'
        server = yubi or is_true(server_mode)
        bodies = list(_mujoco_entities.read(scene).entities)
        if bodies or server:
            base = (context.launch_configurations.get('mujoco_plugins_config')
                    or os.path.join(get_package_share_directory(_package(robot)), 'config', 'mujoco_plugins.yaml'))
            extra['mujoco_plugins_config'] = _mujoco_plugins.write(
                base, bodies, os.path.splitext(scene)[0] + '_plugins.yaml')
        actions = [robot_launch(context, robot, 'mujoco', extra=extra), *viewer(context, robot, 'mujoco')]
        if server:
            script = os.path.join(get_package_prefix('sobits_sim_worlds'), 'lib', 'sobits_sim_worlds',
                                  'mujoco_sim_server.py')
            actions.append(ExecuteProcess(cmd=[script, '--scene', scene, '--ns', ns, *(['--yubi'] if yubi else [])],
                                          output='screen'))
        return actions
    return _launch('mujoco', robot, setup)
