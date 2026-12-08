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

from sobits_sim_worlds.worldgen import layout
from sobits_sim_worlds.worldgen.placement import generate_random_object_specs, layout_text
from sobits_sim_worlds.worldgen.humans import generate_human_spawn_poses
from sobits_sim_worlds.launch_utils import (GENERATED_PREFIX, build_gz_resource_path, cleanup_on_shutdown, gz_world_file, gz_world_name,
                                            is_true)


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
        description='World layout to add objects to (a name of config/worlds, or a layout file). With '
                    'launch_gazebo:=false: the world that is running (a layout, or its world file).',
    )

    placement_config_arg = DeclareLaunchArgument(
        'placement_config',
        default_value='',
        description='Where the placement_areas come from: empty = the base world layout\'s own; else another world '
                    'layout, or a YAML file with a placement_areas key.',
    )

    seed_arg = DeclareLaunchArgument(
        'seed', 
        default_value='', 
        description='Optional seed for deterministic placement.'
    )

    object_count_arg = DeclareLaunchArgument(
        'object_count', 
        default_value='15', 
        description='Number of random objects (config/object_catalog.yaml) to place.'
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

    save_world_arg = DeclareLaunchArgument(
        'save_world',
        default_value='false',
        description='If true, keep the generated world as the world layout config/worlds/<output_world_name>.yaml '
                    '(it extends base_world; launch it later by name, in any simulator).',
    )

    output_world_name_arg = DeclareLaunchArgument(
        'output_world_name',
        default_value='',
        description='Name of the world layout save_world writes.',
    )

    return LaunchDescription(
        [
            launch_gazebo_arg,
            DeclareLaunchArgument('headless', default_value='false',
                                  description='Gazebo server only, no GUI (world.launch.py headless).'),
            base_world_arg,
            placement_config_arg,
            seed_arg,
            object_count_arg,
            spawn_on_start_arg,
            human_count_arg,
            human_model_arg,
            save_world_arg,
            output_world_name_arg,
            OpaqueFunction(function=_launch_setup),
        ]
    )

def _layouts_output_dir(package_share):
    """config/worlds of the source tree (layout.LAYOUTS_DIR with a symlink install), else of the installed share."""
    return layout.LAYOUTS_DIR if layout.LAYOUTS_DIR.is_dir() else Path(package_share) / 'config' / 'worlds'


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
    package_share = get_package_share_directory('sobits_sim_worlds')
    models_package_root = os.path.join(package_share, 'models')
    launch_gazebo = is_true(LaunchConfiguration('launch_gazebo').perform(context))
    spawn_on_start = is_true(LaunchConfiguration('spawn_on_start').perform(context))
    base_world = LaunchConfiguration('base_world').perform(context)
    placement_config = LaunchConfiguration('placement_config').perform(context) or base_world

    seed = LaunchConfiguration('seed').perform(context)
    object_count = LaunchConfiguration('object_count').perform(context)
    human_count = int(LaunchConfiguration('human_count').perform(context))
    human_model = LaunchConfiguration('human_model').perform(context)
    save_world = is_true(LaunchConfiguration('save_world').perform(context))
    output_world_name = LaunchConfiguration('output_world_name').perform(context)

    temp_paths = []
    generated_world = ''
    if launch_gazebo:
        # The random world is a world layout that extends base_world (ADR 0006); Gazebo loads its composed SDF.
        if not layout.exists(base_world):
            raise RuntimeError(f'base_world {base_world!r} is not a world layout ({", ".join(layout.names())}).')
        base_name = layout.resolve(base_world).stem
        specs = generate_random_object_specs(base_world, placement_config, int(object_count),
                                             seed=int(seed) if seed else None)
        if save_world:
            if not output_world_name:
                raise RuntimeError('save_world was enabled, but output_world_name was not provided.')
            if layout.exists(output_world_name):
                raise RuntimeError(f'output_world_name {output_world_name!r} is already a world layout.')
            layout_file = _layouts_output_dir(package_share) / (Path(output_world_name).stem + '.yaml')
        else:
            fd, temp_layout = tempfile.mkstemp(prefix='%srandom_%s_' % (GENERATED_PREFIX, base_name), suffix='.yaml')
            os.close(fd)
            layout_file = Path(temp_layout)
            temp_paths.append(temp_layout)
        layout_file.write_text(layout_text(
            base_name, specs, 'random_world.launch.py%s.' % (', seed %s' % seed if seed else '')))
        generated_world = gz_world_file(str(layout_file))
        temp_paths.append(generated_world)
    elif save_world:
        launch.logging.get_logger('launch').warning('save_world is ignored when launch_gazebo:=false.')

    world_reference_path = generated_world if launch_gazebo else gz_world_file(base_world)
    if not launch_gazebo:
        temp_paths.append(world_reference_path)
    world_reference_path = generated_world if launch_gazebo else base_world
    world_name = gz_world_name(world_reference_path)
    human_spawn_poses = generate_human_spawn_poses(
        world_reference_path, models_package_root, human_count, seed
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

    launch.logging.get_logger('launch').info(
        f"{'Generated world' if launch_gazebo else 'Attached base world'}: "
        f"{layout_file if launch_gazebo else base_world}"
    )

    return actions + cleanup_on_shutdown(*temp_paths)
