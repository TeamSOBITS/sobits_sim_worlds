"""Gazebo with random objects on the furniture of a world: the random: block of a task (config/tasks, ADR 0003;
worldgen.placement) is drawn once, written as a concrete task (objects with on_surface) and Gazebo starts through
world.launch.py world:=<base_world> task:=<that task>. random_world_manager.py then serves /random_world/regenerate
and /random_world/clear. With launch_gazebo:=false the manager attaches to a running Gazebo instead.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import launch.logging

import os
import tempfile
from pathlib import Path

from sobits_sim_worlds.scene import spec
from sobits_sim_worlds.worldgen import placement
from sobits_sim_worlds.worldgen.humans import generate_human_spawn_poses
from sobits_sim_worlds.launch_utils import (GENERATED_PREFIX, build_gz_resource_path, cleanup_on_shutdown, gz_world_file,
                                            gz_world_name, is_true)

DEFAULT_WORLD = 'rcjo2025_arena'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'launch_gazebo', default_value='true',
            description='If false, attach the random world services to an already running Gazebo.'),
        DeclareLaunchArgument(
            'spawn_on_start', default_value='false',
            description='If true, spawn random objects on manager startup when attaching to an existing Gazebo.'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Gazebo server only, no GUI (world.launch.py headless).'),
        DeclareLaunchArgument(
            'base_world', default_value='',
            description='World layout to add objects to (a name of config/worlds, or a layout file); default: the '
                        f'world of task, else {DEFAULT_WORLD}. With launch_gazebo:=false: the world that is running.'),
        DeclareLaunchArgument(
            'task', default_value='',
            description='Task whose random: block places the objects, <task>[:<preset>] (config/tasks/<task>.yaml, '
                        'or <package>/<task>); default: <base_world>_random when it exists, else every surface of '
                        "the world's furniture (seats, beds and surfaces above 1.6 m left out)."),
        DeclareLaunchArgument('seed', default_value='',
                              description="Seed for the same objects again; empty = the task's seed (if any)."),
        DeclareLaunchArgument('object_count', default_value='',
                              description="Number of random objects (config/object_catalog.yaml); empty = the "
                                          "task's count (15 by default)."),
        DeclareLaunchArgument('human_count', default_value='0',
                              description='Number of humans to spawn using gz_human_sim.'),
        DeclareLaunchArgument('human_model', default_value='person_standing',
                              description='Human model preset passed to gz_human_sim.'),
        DeclareLaunchArgument(
            'save_task', default_value='false',
            description='If true, keep the generated objects as the task config/tasks/<output_task_name>.yaml (for '
                        'base_world; launch it later with world.launch.py world:=<base_world> '
                        'task:=<output_task_name>, in any simulator).'),
        DeclareLaunchArgument('output_task_name', default_value='',
                              description='Name of the task save_task writes.'),
        OpaqueFunction(function=_launch_setup),
    ])


def _tasks_output_dir(package_share):
    """config/tasks of the source tree (spec.TASKS_DIR with a symlink install), else of the installed share."""
    return spec.TASKS_DIR if spec.TASKS_DIR.is_dir() else Path(package_share) / 'config' / 'tasks'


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
    launch_gazebo = is_true(arg('launch_gazebo'))
    task = arg('task')
    seed, object_count = arg('seed'), arg('object_count')
    human_count, human_model = int(arg('human_count')), arg('human_model')
    save_task, output_task_name = is_true(arg('save_task')), arg('output_task_name')
    log = launch.logging.get_logger('launch')

    scene, preset = spec.random_task(task, arg('base_world') or ('' if task else DEFAULT_WORLD))
    base_world = arg('base_world') or scene.world_name()
    block = scene.presets[preset]['random'] or {}
    prefix = block.get('prefix', placement.DEFAULT_PREFIX) if isinstance(block, dict) else placement.DEFAULT_PREFIX
    source = '%s:%s' % (scene.path.stem, preset) if scene.path.is_file() else 'the default surfaces'

    temp_paths, task_file = [], ''
    if launch_gazebo:
        models = scene.random_models(preset, count=int(object_count) if object_count else None,
                                     seed=int(seed) if seed else None)
        if save_task:
            if not output_task_name:
                raise RuntimeError('save_task was enabled, but output_task_name was not provided.')
            out = _tasks_output_dir(package_share) / (Path(output_task_name).stem + '.yaml')
            if out.exists():
                raise RuntimeError(f'output_task_name {output_task_name!r} is already a task ({out}).')
            task_file = str(out)
        else:
            fd, task_file = tempfile.mkstemp(prefix='%srandom_task_%s_' % (GENERATED_PREFIX, Path(base_world).stem),
                                             suffix='.yaml')
            os.close(fd)
            temp_paths.append(task_file)
        Path(task_file).write_text(placement.task_text(
            scene.world_name() if scene.path.is_file() else base_world, scene.raw_models(preset) + models,
            'Generated by random_world.launch.py from %s%s.' % (source, ', seed %s' % seed if seed else '')))
    elif save_task:
        log.warning('save_task is ignored when launch_gazebo:=false.')

    # the composed base world (furniture): the world name, and the floor the humans are placed on
    world_reference_path = gz_world_file(base_world)
    temp_paths.append(world_reference_path)
    world_name = gz_world_name(world_reference_path)
    human_spawn_poses = generate_human_spawn_poses(world_reference_path, models_package_root, human_count, seed)

    if launch_gazebo:
        # world.launch.py composes the base world with the generated task's objects, sets GZ_SIM_RESOURCE_PATH and
        # runs gzserver (simulation_interfaces under /gzserver). paused: the world starts paused, as before.
        actions = [_include('sobits_sim_worlds', 'world.launch.py',
                            {'world': base_world, 'task': os.path.abspath(task_file), 'paused': 'true',
                             'headless': arg('headless')})]
    else:
        # Gazebo is already running (a robot bringup's gzserver): the manager talks to it over /gzserver.
        actions = [SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=build_gz_resource_path(package_share))]

    actions.append(Node(
        package='sobits_sim_worlds',
        executable='random_world_manager.py',
        output='screen',
        parameters=[{
            'world_name': world_name,
            'base_world': base_world,
            'task': task if task else (scene.path.stem + ':' + preset if scene.path.is_file() else ''),
            'initial_task': os.path.abspath(task_file) if task_file else '',
            'seed': seed,
            'object_count': int(object_count) if object_count else -1,
            'object_prefix': prefix,
            'pause_physics_during_reconfigure': True,
            'spawn_on_start': is_true(arg('spawn_on_start')),
        }],
    ))

    for index, (x, y, z, yaw) in enumerate(human_spawn_poses, start=1):
        actions.append(_spawn_human(f'human_{index}', f'gz_human_{index}', world_name, human_model, x, y, z, yaw))

    log.info(f"Random objects of {source} on {base_world}"
             + (f': task {task_file}' if task_file else ' (attached to the running Gazebo)'))
    return actions + cleanup_on_shutdown(*temp_paths)
