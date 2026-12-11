"""A world with random objects on its furniture, in Gazebo, MuJoCo or Isaac Sim: the random: block of a task
(config/tasks, ADR 0003; worldgen.placement) is drawn once, written as a concrete task (objects with on_surface) and
the world starts with it: Gazebo through world.launch.py world:=<base_world> task:=<that task>, MuJoCo / Isaac Sim
through sim_world.launch.py simulator:=<simulator> world:=<base_world> world_task:=<that task>. The world reset node
(world_reset_node.py, world_reset.backend = simulator) then serves /world_reset_node/reset_simulation
(simulation_interfaces/srv/ResetSimulation) for the random task: SCOPE_STATE (2) draws the random objects anew on the
furniture, SCOPE_SPAWNED (4) removes them. object_count / seed are written into the task the node resets (a
temporary copy of the random task), so they hold for every reset. With launch_simulator:=false the node attaches to a
running simulator instead. People: gz_human_sim in Gazebo; static person models of the launch task in MuJoCo / Isaac.

  ros2 launch sobits_sim_worlds random_world.launch.py base_world:=rcjo2025_arena object_count:=8 [simulator:=mujoco]
  ros2 service call /world_reset_node/reset_simulation simulation_interfaces/srv/ResetSimulation "{scope: 2}"
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import launch.logging

import os
import tempfile
from pathlib import Path

import yaml

from sobits_sim_worlds.scene import spec
from sobits_sim_worlds.worldgen import placement
from sobits_sim_worlds.worldgen.gpsr import PERSON_MODEL
from sobits_sim_worlds.worldgen.humans import generate_human_spawn_poses
from sobits_sim_worlds.launch_utils import (GENERATED_PREFIX, build_gz_resource_path, cleanup_on_shutdown, gz_world_file,
                                            gz_world_name, is_true)

DEFAULT_WORLD = 'rcjo2025_arena'
SIMULATORS = ('gz', 'mujoco', 'isaac')
GZ_HUMAN_MODEL = 'person_standing'  # gz_human_sim preset


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulator', default_value='gz', description=' | '.join(SIMULATORS)),
        DeclareLaunchArgument(
            'launch_simulator', default_value='true',
            description='If false, attach the world reset node to an already running simulator (its random objects '
                        'are drawn by the first reset).'),
        DeclareLaunchArgument(
            'spawn_on_start', default_value='false',
            description='If true, call /world_reset_node/reset_simulation once at startup (scope 2) when attaching '
                        'to a running simulator, so the random objects are there without a first service call.'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='gz: server only, no GUI (world.launch.py headless).'),
        DeclareLaunchArgument('asset_root', default_value='',
                              description='mujoco / isaac: directory holding mjcf/ and usd/ (empty: export/).'),
        DeclareLaunchArgument(
            'base_world', default_value='',
            description='World layout to add objects to (a name of config/worlds, or a layout file); default: the '
                        f'world of task, else {DEFAULT_WORLD}. With launch_simulator:=false: the world that is running.'),
        DeclareLaunchArgument(
            'task', default_value='',
            description='Task whose random: block places the objects (config/tasks/<task>.yaml, '
                        '<package>/<task> or a task file); default: <base_world>_random when it exists, else every surface of '
                        "the world's furniture (seats, beds and surfaces above 1.6 m left out)."),
        DeclareLaunchArgument('seed', default_value='',
                              description="Seed for the same objects again (at launch and at every reset); empty = "
                                          "the task's seed (if any; else every reset draws another set)."),
        DeclareLaunchArgument('object_count', default_value='',
                              description="Number of random objects (config/object_catalog.yaml), at launch and at "
                                          "every reset; empty = the task's count (15 by default)."),
        DeclareLaunchArgument('human_count', default_value='0',
                              description='Number of people on free floor: gz_human_sim in Gazebo, static models '
                                          'of the launch task in MuJoCo / Isaac Sim (not when attaching there).'),
        DeclareLaunchArgument('human_model', default_value='',
                              description=f'gz: gz_human_sim preset (empty: {GZ_HUMAN_MODEL}); mujoco / isaac: an '
                                          f'exported model name or uri (empty: {PERSON_MODEL}).'),
        DeclareLaunchArgument(
            'save_task', default_value='false',
            description='If true, keep the objects drawn at launch as the task config/tasks/<output_task_name>.yaml '
                        '(for base_world; launch it later with world.launch.py world:=<base_world> '
                        'task:=<output_task_name>, in any simulator). Resets still draw from the random task.'),
        DeclareLaunchArgument('output_task_name', default_value='',
                              description='Name of the task save_task writes.'),
        OpaqueFunction(function=_launch_setup),
    ])


def _tasks_output_dir(package_share):
    """config/tasks of the source tree (spec.TASKS_DIR with a symlink install), else of the installed share."""
    return spec.TASKS_DIR if spec.TASKS_DIR.is_dir() else Path(package_share) / 'config' / 'tasks'


def _reset_task_text(scene, base_world, count, seed):
    """YAML text of the task the reset node re-draws: the random task (its file, or the built-in defaults for
    base_world) with object_count / seed written into its random: block."""
    doc = dict(yaml.safe_load(scene.path.read_text()) or {}) if scene.path.is_file() else {'world': base_world}
    block = doc.get('random')
    block = dict(block) if isinstance(block, dict) else {}
    if count != '':
        block['count'] = int(count)
    if seed != '':
        block['seed'] = int(seed)
    doc['random'] = block
    return ('# Task the world reset node of random_world.launch.py re-draws (from %s).\n'
            % (scene.name if scene.path.is_file() else 'the default surfaces')) + yaml.safe_dump(doc, sort_keys=False)


def _include(package, launch_file, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(get_package_share_directory(package), 'launch', launch_file)]),
        launch_arguments=list(arguments.items()),
    )


def _spawn_human(namespace, model_name, world_name, human_model, x, y, z, yaw, teleop=False):
    return _include('gz_human_sim', 'spawn_human.launch.py', {
        'namespace': namespace,
        'world_name': world_name,
        'enable_teleop': 'true' if teleop else 'false',
        'model_name': model_name,
        'human_model': human_model,
        'x': str(x), 'y': str(y), 'z': str(z), 'yaw': str(yaw),
    })


def _launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    package_share = get_package_share_directory('sobits_sim_worlds')
    models_package_root = os.path.join(package_share, 'models')
    simulator = arg('simulator')
    if simulator not in SIMULATORS:
        raise RuntimeError(f"simulator '{simulator}': " + ' | '.join(SIMULATORS))
    gz = simulator == 'gz'
    launch_sim = is_true(arg('launch_simulator'))
    task = arg('task')
    seed, object_count = arg('seed'), arg('object_count')
    human_count, human_model = int(arg('human_count')), arg('human_model') or (GZ_HUMAN_MODEL if gz else PERSON_MODEL)
    if not gz and '://' not in human_model:
        human_model = 'model://' + human_model
    save_task, output_task_name = is_true(arg('save_task')), arg('output_task_name')
    log = launch.logging.get_logger('launch')

    scene = spec.random_task(task, arg('base_world') or ('' if task else DEFAULT_WORLD))
    base_world = arg('base_world') or scene.world_name()
    source = scene.name if scene.path.is_file() else 'the default surfaces'

    temp_paths, task_file = [], ''
    # The task the reset node re-draws: object_count / seed written into it, so every reset keeps them.
    fd, reset_task = tempfile.mkstemp(prefix='%sreset_task_%s_' % (GENERATED_PREFIX, Path(base_world).stem),
                                      suffix='.yaml')
    os.close(fd)
    temp_paths.append(reset_task)
    Path(reset_task).write_text(_reset_task_text(scene, base_world, object_count, seed))

    # the composed base world (furniture): the world name, and the floor the humans are placed on
    world_reference_path = gz_world_file(base_world)
    temp_paths.append(world_reference_path)
    world_name = gz_world_name(world_reference_path)
    human_spawn_poses = generate_human_spawn_poses(world_reference_path, models_package_root, human_count, seed)
    people = []  # MuJoCo / Isaac Sim: static person models of the launch task
    if not gz and human_spawn_poses:
        if launch_sim:
            people = [{'name': 'human_%d' % i, 'uri': human_model, 'static': True,
                       'pose': {'x': x, 'y': y, 'z': z, 'yaw': yaw}}
                      for i, (x, y, z, yaw) in enumerate(human_spawn_poses, start=1)]
        else:
            log.warning(f'human_count is ignored when attaching to {simulator}: people come with the launch task.')
        human_spawn_poses = []

    if launch_sim:
        models = scene.random_models(count=int(object_count) if object_count else None,
                                     seed=int(seed) if seed else None)
        if save_task:
            if not output_task_name:
                raise RuntimeError('save_task was enabled, but output_task_name was not provided.')
            out = _tasks_output_dir(package_share) / (Path(output_task_name).stem + '.yaml')
            if out.exists():
                raise RuntimeError(f'output_task_name {output_task_name!r} is already a task ({out}).')
            task_file = str(out)
        elif gz:
            fd, task_file = tempfile.mkstemp(prefix='%srandom_task_%s_' % (GENERATED_PREFIX, Path(base_world).stem),
                                             suffix='.yaml')
            os.close(fd)
            temp_paths.append(task_file)
        else:
            # one name per world: MuJoCo / Isaac Sim compose <world>__<task> beside the export, rewritten per launch;
            # in a private per-user directory, not the shared temp dir
            cache = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache') / 'sobits_sim_worlds'
            cache.mkdir(mode=0o700, parents=True, exist_ok=True)
            task_file = str(cache / ('%srandom_task_%s.yaml' % (GENERATED_PREFIX, Path(base_world).stem)))
            temp_paths.append(task_file)
        Path(task_file).write_text(placement.task_text(
            scene.world_name() if scene.path.is_file() else base_world, scene.raw_models() + models + people,
            'Generated by random_world.launch.py from %s%s.' % (source, ', seed %s' % seed if seed else '')))
    elif save_task:
        log.warning('save_task is ignored when launch_simulator:=false.')

    if launch_sim and gz:
        # world.launch.py composes the base world with the generated task's objects, sets GZ_SIM_RESOURCE_PATH and
        # runs gzserver (simulation_interfaces under /gzserver). paused: the world starts paused, as before.
        actions = [_include('sobits_sim_worlds', 'world.launch.py',
                            {'world': base_world, 'task': os.path.abspath(task_file), 'paused': 'true',
                             'headless': arg('headless')})]
    elif launch_sim:
        # mujoco_sim_server (services under /mujoco_sim_server) or the Isaac Sim runner, on the world composed with
        # the task: its objects are free bodies the reset node finds by name
        actions = [_include('sobits_sim_worlds', 'sim_world.launch.py',
                            {'simulator': simulator, 'world': base_world, 'world_task': os.path.abspath(task_file),
                             'asset_root': arg('asset_root'), 'headless': 'true'})]
    elif gz:
        # Gazebo is already running (a robot bringup's gzserver): the node talks to it over /gzserver.
        actions = [SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=build_gz_resource_path(package_share))]
    else:
        actions = []

    # The objects the world starts with are named <prefix>_<model>_<n>: the node's first reset finds them
    # (SceneResetter) and removes those it does not draw again.
    actions.append(Node(
        package='sobits_sim_worlds',
        executable='world_reset_node.py',
        name='world_reset_node',
        output='screen',
        parameters=[{
            'world_reset.task': reset_task,
            'world_reset.backend': simulator,
            'world_reset.settle_s': 0.0,
            'use_sim_time': True,
        }],
    ))
    if not launch_sim and is_true(arg('spawn_on_start')):
        actions.append(ExecuteProcess(
            cmd=['ros2', 'service', 'call', '/world_reset_node/reset_simulation',
                 'simulation_interfaces/srv/ResetSimulation', '{scope: 2}'],
            output='screen'))

    for index, (x, y, z, yaw) in enumerate(human_spawn_poses, start=1):
        actions.append(_spawn_human(f'human_{index}', f'gz_human_{index}', world_name, human_model, x, y, z, yaw))

    log.info(f"Random objects of {source} on {base_world}"
             + (f' in {simulator}: task {task_file}' if task_file else f' (attached to the running {simulator})'))
    return actions + cleanup_on_shutdown(*temp_paths)
