"""Load a Gazebo world: compose its layout (or resolve the file and expand xacro), run it in ros_gz_sim gzserver.

gzserver also serves simulation_interfaces under /gzserver (spawn / delete / entity state / pause / reset; see
sobits_sim_worlds.sim_control.SceneClient); /clock is bridged to ROS once it answers. The GUI attaches with
gz sim -g unless headless. Gazebo's own gz-transport services (/world/<name>/create, remove, set_pose, control)
stay available to gz tools; they are not bridged to ROS.

Other packages should include this rather than re-deriving world paths
(see sobits_sim_worlds.sim_launch, the Gazebo backend of the robots' sim_minimal.launch.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import os

from sobits_sim_worlds.launch_utils import (
    EXTERNAL_WORLDS,
    build_gz_resource_path,
    cleanup_on_shutdown,
    gz_world_file,
    is_true,
    parse_xacro_args,
    world_names,
)
from sobits_sim_worlds.sim_launch import world_task


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='rcjo2025_arena',
            description=(
                'World to load. A world layout of config/worlds (shell + models, composed at load) or a world '
                f'file under sobits_sim_worlds/worlds ({", ".join(world_names())}), one of the '
                'external aliases '
                f'({", ".join(sorted(EXTERNAL_WORLDS))}), or an absolute path.'
            ),
        ),
        DeclareLaunchArgument(
            'closed',
            default_value='false',
            description=(
                'Closed environment: 2.5 m walls + solid ceiling + per-room '
                'lights. The sobits_sim_worlds arenas implement it; forwarded '
                'to xacro and ignored by every other world.'
            ),
        ),
        DeclareLaunchArgument(
            'world_args',
            default_value='',
            description=(
                'More xacro args for the world, space separated name:=value '
                '(e.g. "person_sofa:=owada_sitting person_chair_right:=none" '
                'for rcw2026_hri). Worlds ignore args they do not declare.'
            ),
        ),
        DeclareLaunchArgument(
            'task',
            default_value='',
            description=(
                "Task whose objects are spawned into the world once gzserver runs (world_task.py): config/tasks/<task>.yaml, <package>/<task> (that package's config/tasks) or a task file; empty = furniture only (a world reset spawns its task's objects itself)."
            ),
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description=(
                'No GUI: gz sim -g is not started. Sensors still render (headless when there is no display).'
            ),
        ),
        DeclareLaunchArgument(
            'paused',
            default_value='false',
            description=(
                'Pause the simulation once gzserver answers (simulation_interfaces set_simulation_state; '
                'play with scripts/sim_state.py play). The first physics steps run before the pause.'
            ),
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=build_gz_resource_path(
                get_package_share_directory('sobits_sim_worlds')),
        ),
        OpaqueFunction(function=_launch_setup),
    ])


def _launch_setup(context, *args, **kwargs):
    world = LaunchConfiguration('world').perform(context)
    closed = LaunchConfiguration('closed').perform(context)
    headless = is_true(LaunchConfiguration('headless').perform(context))
    paused = is_true(LaunchConfiguration('paused').perform(context))
    closed = 'true' if is_true(closed) else 'false'

    # A layout is composed (shell + includes); a world file has its xacro expanded so macro-generated models
    # actually spawn (no-op for plain .sdf / .world).
    world_args = LaunchConfiguration('world_args').perform(context)
    world_file = gz_world_file(world, closed == 'true', parse_xacro_args(world_args))

    # gzserver has no --headless-rendering: without a display, Ogre2 falls back to headless (EGL) by itself.
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_server.launch.py')]),
        launch_arguments=[('world_sdf_file', world_file)],
    )]
    if not headless:
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g'], output='screen'))
    script = os.path.join(get_package_prefix('sobits_sim_worlds'), 'lib', 'sobits_sim_worlds', 'sim_state.py')
    # /clock is bridged once gzserver answers: a bridge started with it lost the clock in about 1 launch of 3
    ready = ExecuteProcess(cmd=[script, 'wait', '--sim', 'gz'], output='log')
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='log',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    actions += [ready, RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=[clock]))]
    if paused:
        actions.append(ExecuteProcess(cmd=[script, 'pause', '--sim', 'gz'], output='screen'))
    actions += world_task('gz', world, LaunchConfiguration('task').perform(context), world_args=world_args)
    return actions + cleanup_on_shutdown(world_file)  # the composed / expanded SDF in the temp dir
