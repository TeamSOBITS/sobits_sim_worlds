"""Start a world alone in Gazebo, MuJoCo or Isaac Sim; robots are spawned into it later (world first, robot later).

  ros2 launch sobits_sim_worlds sim_world.launch.py simulator:=gz|mujoco|isaac world:=rcw2026_arena
      [headless:=true] [world_closed:=false] [world_task:=] [asset_root:=]

The world owns /clock in every simulator, and each serves simulation_interfaces for spawning:
- gz: world.launch.py (gzserver, services under /gzserver, its /clock bridge).
- mujoco: mujoco_ros2_control's mujoco_sim_server on the exported world MJCF (services under /mujoco_sim_server;
  robots get ros2_control through MujocoRemoteSystem). Needs the mujoco_ros2_control fork with the server
  (branch feat/runtime-spawn), not the 0.1.2 release.
- isaac: the Isaac Sim runner on the host (urdf2usd_ros scripts/isaac_sim.sh) loads the exported USD world and plays.

world_task:=<task> spawns the task's objects into the running world (world_task.py; the world file holds the
furniture only). A spawner then adds the robot, e.g. sobits_teleop's floating rig (sobits_teleop.launch.py robot_name:=yubi_floating).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from sobits_sim_worlds import sim_launch as sl

SIMULATORS = ('gz', 'mujoco', 'isaac')


def launch_setup(context):
    simulator = sl.arg(context, 'simulator')
    if simulator not in SIMULATORS:
        raise RuntimeError(f"simulator '{simulator}': " + ' | '.join(SIMULATORS))
    world = sl.arg(context, 'world')
    context.launch_configurations['world_model'] = world  # read by sim_launch.world_asset
    headless = sl.is_true(sl.arg(context, 'headless'))

    if simulator == 'gz':
        return [
            sl.include('sobits_sim_worlds', 'world.launch.py', {
                'world': world, 'closed': sl.arg(context, 'world_closed'), 'task': sl.arg(context, 'world_task'),
                'headless': str(headless).lower(), 'paused': 'false', 'world_args': '',
            }),
        ]

    fmt = 'mjcf' if simulator == 'mujoco' else 'usd'
    root = sl.asset_root(context, fmt)
    world_path = sl.world_asset(context, root, fmt)
    sl.require_files(world_path, what=f'{simulator} world')
    task = sl.world_task(simulator, world, sl.arg(context, 'world_task'), root)
    if simulator == 'mujoco':
        return task + [Node(
            package='mujoco_ros2_control',
            executable='mujoco_sim_server',
            output='screen',
            parameters=[{
                'world': world_path,
                'integrator': sl.arg(context, 'integrator'),
                'camera_rate': float(sl.arg(context, 'camera_rate')),
                'command_filter': float(sl.arg(context, 'command_filter')),
            }],
        )]
    # isaac: the runner already runs on the host; load the world (it stops the sim) and play
    timeout = sl.arg(context, 'wait_timeout')
    wait = sl.isaac_sim_control('wait', '--timeout', timeout)
    load = sl.isaac_sim_control('load-world', world_path, '--timeout', timeout)
    play = sl.isaac_sim_control('state', 'play', '--timeout', timeout)
    return [wait, sl._then(wait, [load], 'wait'), sl._then(load, [play], 'load-world'),
            *([sl._then(play, task, 'play')] if task else [])]


def generate_launch_description():
    args = [
        ('simulator', 'gz', ' | '.join(SIMULATORS)),
        ('world', 'rcw2026_arena', 'world layout (config/worlds), e.g. rcw2026_arena'),
        ('world_closed', 'false', 'closed variant (walls + ceiling)'),
        ('world_task', '', 'task whose objects are spawned into the world once it runs (world_task.py)'),
        ('headless', 'true', 'gz: no GUI'),
        ('asset_root', '', 'mujoco / isaac: directory holding mjcf/ and usd/ (empty: export/)'),
        ('integrator', 'implicitfast', 'mujoco: integrator of the scene'),
        # Remote ros2_control commands arrive in irregular steps (gaps up to ~24 ms); stepped arm targets shook grasped
        # objects loose (SOBIT HOME). Every position servo follows its target through this first-order filter
        ('command_filter', '0.02', 'mujoco: time constant [s] of the filter on every position target (0: none)'),
        ('camera_rate', '30.0', 'mujoco: camera images per second of spawned robots (0: none)'),
        ('wait_timeout', '120', 'isaac: seconds to wait for the runner'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
        + [OpaqueFunction(function=launch_setup)]
    )
