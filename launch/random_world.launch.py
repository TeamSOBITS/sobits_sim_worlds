from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import launch.logging

import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

from sobits_sim_worlds.assets import layout
from sobits_sim_worlds.worldgen.placement import MARKER, generate_random_object_specs, render_random_includes
from sobits_sim_worlds.worldgen.humans import generate_human_spawn_poses
from sobits_sim_worlds.launch_utils import (build_gz_resource_path, cleanup_on_shutdown, gz_world_file, gz_world_name,
                                            is_true, layout_name)


def generate_launch_description():
    launch_gazebo_arg = DeclareLaunchArgument(
        'launch_gazebo',
        default_value='true',
        description='If false, attach runtime random world services to an already running Gazebo.',
    )

    spawn_on_start_arg = DeclareLaunchArgument(
        'spawn_on_start',
        default_value='false',
        description='If true, spawn a random layout on manager startup when attaching to an existing Gazebo.',
    )

    base_world_arg = DeclareLaunchArgument(
        'base_world',
        default_value='rcjo2025_arena',
        description='Base world to populate: a world layout of config/worlds (composed to SDF here) or a world file '
                    f'path; it needs the {MARKER} marker.',
    )

    placement_config_arg = DeclareLaunchArgument(
        'placement_config',
        default_value='',
        description='Where the placement_areas come from: empty = the base world layout\'s own placement_areas; else a '
                    'world layout name or file, or a YAML file with placement_areas.',
    )

    models_root_arg = DeclareLaunchArgument(
        'models_root',
        default_value=PathJoinSubstitution([
            get_package_share_directory('sobits_sim_worlds'),
            'models',
            'ycb',
        ]),
        description='Root directory of YCB models.',
    )

    seed_arg = DeclareLaunchArgument(
        'seed', 
        default_value='', 
        description='Optional seed for deterministic placement.'
    )

    object_count_arg = DeclareLaunchArgument(
        'object_count', 
        default_value='15', 
        description='Number of random YCB objects to place.'
    )

    human_count_arg = DeclareLaunchArgument(
        'human_count',
        default_value='0',
        description='Number of humans to spawn using gz_human_sim.',
    )

    human_model_arg = DeclareLaunchArgument(
        'human_model',
        default_value='person_standing',
        description='Human model preset passed to gz_human_sim.',
    )

    task_command_arg = DeclareLaunchArgument(
        'task_command',
        default_value='',
        description='Optional GPSR task command used to add task-specific object/human spawns.',
    )

    gpsr_groq_model_arg = DeclareLaunchArgument(
        'gpsr_groq_model',
        default_value='openai/gpt-oss-120b',
        description='Groq model name used via groq_ros for task spawn planning.',
    )
    
    save_world_arg = DeclareLaunchArgument(
        'save_world',
        default_value='false',
        description='If true, keep the generated world at output_world_name instead of only using a temporary file.',
    )

    output_world_name_arg = DeclareLaunchArgument(
        'output_world_name',
        default_value='rcjo2025_version_1',
        description='Optional output world filename saved under sobits_sim_worlds/worlds.',
    )

    return LaunchDescription(
        [
            launch_gazebo_arg,
            DeclareLaunchArgument('headless', default_value='false',
                                  description='Gazebo server only, no GUI (world.launch.py headless).'),
            base_world_arg,
            placement_config_arg,
            models_root_arg,
            seed_arg,
            object_count_arg,
            spawn_on_start_arg,
            human_count_arg,
            human_model_arg,
            task_command_arg,
            gpsr_groq_model_arg,
            save_world_arg,
            output_world_name_arg,
            OpaqueFunction(function=_launch_setup),
        ]
    )

def _resolve_worlds_output_dir(package_share):
    """worlds/ of the source tree (layout.PKG with a symlink install), else of the installed share."""
    source_worlds_dir = layout.PKG / 'worlds'
    return str(source_worlds_dir) if source_worlds_dir.is_dir() else os.path.join(package_share, 'worlds')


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


def _normalize_world_filename(output_world_name):
    if not output_world_name:
        return ''
    if output_world_name.endswith('.world.xacro') or output_world_name.endswith('.world'):
        return output_world_name
    return output_world_name + '.world.xacro'


def _launch_setup(context, *args, **kwargs):
    package_share = get_package_share_directory('sobits_sim_worlds')
    models_package_root = os.path.join(package_share, 'models')
    launch_gazebo = is_true(LaunchConfiguration('launch_gazebo').perform(context))
    spawn_on_start = is_true(LaunchConfiguration('spawn_on_start').perform(context))
    base_world = LaunchConfiguration('base_world').perform(context)
    base_world_arg_value = base_world  # a layout name: its placement_areas are the default placement_config
    composed_base = None
    if layout_name(base_world):  # a world layout: its composed SDF (shell + includes) is the template
        base_world = composed_base = gz_world_file(base_world)
    placement_config = LaunchConfiguration('placement_config').perform(context) or base_world_arg_value
    models_root = LaunchConfiguration('models_root').perform(context)

    seed = LaunchConfiguration('seed').perform(context)
    object_count = LaunchConfiguration('object_count').perform(context)
    human_count = int(LaunchConfiguration('human_count').perform(context))
    human_model = LaunchConfiguration('human_model').perform(context)
    task_command = LaunchConfiguration('task_command').perform(context)
    gpsr_groq_model = LaunchConfiguration('gpsr_groq_model').perform(context)
    save_world = LaunchConfiguration('save_world').perform(context)
    output_world_name = LaunchConfiguration('output_world_name').perform(context)

    temp_world_path = None
    generated_world = ''
    if launch_gazebo:
        worlds_dir = _resolve_worlds_output_dir(package_share)
        normalized_output_world_name = _normalize_world_filename(output_world_name)

        if is_true(save_world):
            if not output_world_name:
                raise RuntimeError('save_world was enabled, but output_world_name was not provided.')
            generated_world = os.path.join(worlds_dir, normalized_output_world_name)
            temp_world_path = None
        else:
            fd, generated_world = tempfile.mkstemp(prefix='generated_random_', suffix='.world')
            os.close(fd)
            temp_world_path = generated_world

        base_text = Path(base_world).read_text()
        if MARKER not in base_text:
            raise RuntimeError(f'Marker {MARKER!r} was not found in {base_world}')
        specs = generate_random_object_specs(
            base_world, placement_config, models_root, int(object_count), seed=int(seed) if seed else None)
        Path(generated_world).parent.mkdir(parents=True, exist_ok=True)
        Path(generated_world).write_text(base_text.replace(MARKER, render_random_includes(specs)))
    else:
        if is_true(save_world):
            launch.logging.get_logger('launch').warning(
                'save_world is ignored when launch_gazebo:=false.'
            )
        if task_command:
            raise RuntimeError(
                'task_command is not supported when launch_gazebo:=false because no generated world file is loaded.'
            )

    task_human_spawn_specs = []
    if task_command and launch_gazebo:
        gpsr_spawner = os.path.join(package_share, 'scripts', 'generate_gpsr_task_entities.py')
        task_human_specs_fd, task_human_specs_path = tempfile.mkstemp(prefix='gpsr_task_humans_', suffix='.json')
        os.close(task_human_specs_fd)
        gpsr_command = [
            sys.executable,
            gpsr_spawner,
            '--world',
            generated_world,
            '--base-world',
            base_world,
            '--placement-config',
            placement_config,
            '--models-root',
            models_root,
            '--task-command',
            task_command,
            '--groq-model-name',
            gpsr_groq_model,
            '--seed',
            seed,
            '--human-spawns-output',
            task_human_specs_path,
        ]
        subprocess.check_call(gpsr_command)
        if os.path.exists(task_human_specs_path):
            with open(task_human_specs_path, 'r', encoding='utf-8') as file_obj:
                task_human_spawn_specs = json.load(file_obj) or []
            os.unlink(task_human_specs_path)

    world_reference_path = generated_world if launch_gazebo else base_world
    world_name = gz_world_name(world_reference_path)
    reserved_human_poses = []
    for spec in task_human_spawn_specs:
        missing = [field for field in ('x', 'y', 'z', 'yaw') if field not in spec]
        if missing:
            raise RuntimeError(
                f'task_human_spawn_spec is missing required field(s) {missing}. Entry: {spec!r}'
            )
        reserved_human_poses.append((spec['x'], spec['y'], spec['z'], spec['yaw']))
    human_spawn_poses = generate_human_spawn_poses(
        world_reference_path, models_package_root, human_count, seed, reserved_human_poses
    )

    if launch_gazebo:
        # world.launch.py expands the xacro of the generated world, sets GZ_SIM_RESOURCE_PATH and runs gzserver
        # (simulation_interfaces under /gzserver). paused: the world starts paused, as before.
        actions = [_include('sobits_sim_worlds', 'world.launch.py',
                            {'world': os.path.abspath(generated_world), 'paused': 'true',
                             'headless': LaunchConfiguration('headless').perform(context)})]
    else:
        # Gazebo is already running (a robot bringup's gzserver): the manager talks to it over /gzserver.
        actions = [SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=build_gz_resource_path(package_share))]

    actions.extend([
        Node(
            package='sobits_sim_worlds',
            executable='random_world_manager.py',
            output='screen',
            parameters=[
                {
                    'world_name': world_name,
                    'base_world': base_world,
                    'placement_config': placement_config,
                    'models_root': models_root,
                    'initial_layout_world_path': generated_world if launch_gazebo else '',
                    'seed': seed,
                    'object_count': int(object_count),
                    'object_prefix': 'random_ycb',
                    'pause_physics_during_reconfigure': True,
                    'spawn_on_start': spawn_on_start,
                }
            ],
        ),
    ])

    for index, (x, y, z, yaw) in enumerate(human_spawn_poses, start=1):
        actions.append(_spawn_human(f'human_{index}', f'gz_human_{index}', world_name, human_model, x, y, z, yaw))

    for index, spawn_spec in enumerate(task_human_spawn_specs, start=1):
        actions.append(_spawn_human(
            f'gpsr_human_{index}', f'gpsr_human_{index}', world_name, human_model,
            spawn_spec['x'], spawn_spec['y'], spawn_spec['z'], spawn_spec['yaw'],
            teleop=spawn_spec.get('enable_teleop', False)))
        launch.logging.get_logger('launch').info(
            f"Added GPSR task human spawn: {spawn_spec}"
        )

    launch.logging.get_logger('launch').info(
        f"Total task human spawns added: {len(task_human_spawn_specs)}"
    )
    launch.logging.get_logger('launch').info(f"GPSR task command: {task_command}")
    launch.logging.get_logger('launch').info(
        f"{'Generated world' if launch_gazebo else 'Attached base world'}: {world_reference_path}"
    )

    if temp_world_path:
        def _cleanup_temp_world(context):
            try:
                if os.path.exists(temp_world_path):
                    os.unlink(temp_world_path)
            except OSError as exc:
                launch.logging.get_logger('launch').warning(
                    f'Failed to remove temporary world file {temp_world_path!r}: {exc}'
                )
            return []

        actions.append(RegisterEventHandler(
            event_handler=OnShutdown(
                on_shutdown=[OpaqueFunction(function=_cleanup_temp_world)],
            )
        ))

    return actions + cleanup_on_shutdown(composed_base)
