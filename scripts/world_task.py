#!/usr/bin/env python3
"""Spawn the objects of a task into the running world at their nominal poses, then exit (world_task:= of
sim_world.launch.py, world.launch.py and the robots' sim_minimal.launch.py).
  world_task.py --sim gz|mujoco|isaac --world rcw2026_arena --task sobits_vla_common/tomato_can_trashbin
      [--asset-root <dir>] [--world-args k:=v ...] [--timeout 120]
A world file holds the furniture only, in every simulator; the task's objects are spawned entities (a reset moves or
removes them like any other). A task model named like a piece of the world's furniture replaces it: the furniture is
deleted first (the bin a robot pushes). Models are free bodies unless the task says static. Exit 0 when every model
is in the world, 1 otherwise.
"""
import argparse
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.utilities import remove_ros_args
from simulation_interfaces.srv import SpawnEntity

from sobits_sim_worlds.geometry import quat_from_rpy
from sobits_sim_worlds.launch_utils import parse_xacro_args
from sobits_sim_worlds.scene import spec
from sobits_sim_worlds.sim_control import profiles
from sobits_sim_worlds.sim_control.scene_client import SceneClient
from sobits_sim_worlds.worldgen import layout


def pose_of(p):
    """Layout pose dict -> (x, y, z, qx, qy, qz, qw)."""
    return (p['x'], p['y'], p['z']) + tuple(quat_from_rpy(p['roll'], p['pitch'], p['yaw']))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--sim', default=profiles.AUTO, choices=[profiles.AUTO] + sorted(profiles.PROFILES))
    ap.add_argument('--world', required=True, help='world layout (config/worlds)')
    ap.add_argument('--task', required=True, help='config/tasks/<task>, <package>/<task> or a task file')
    ap.add_argument('--asset-root', default='', help='mujoco / isaac: directory holding mjcf/ and usd/')
    ap.add_argument('--world-args', default='', help="gz: the layout's xacro arguments (k:=v ...)")
    ap.add_argument('--timeout', type=float, default=120.0, help='seconds to wait for the simulator')
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])

    models, replaced = spec.world_task(layout.load(a.world, args=parse_xacro_args(a.world_args)), a.task)
    rclpy.init()
    node = rclpy.create_node('world_task')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    log = node.get_logger()
    client = SceneClient(node, a.sim, asset_root=a.asset_root or None, callback_group=ReentrantCallbackGroup(),
                         timeout_s=60.0, detect_timeout_s=a.timeout)
    try:
        service = client.profile.service('spawn_entity')
    except RuntimeError as e:
        log.error(str(e))
        return 1
    if not node.create_client(SpawnEntity, service).wait_for_service(timeout_sec=a.timeout):
        log.error('%s not available after %.0f s: is the simulator running?' % (service, a.timeout))
        return 1
    start, failed = time.monotonic(), []
    for name in replaced:
        if not client.delete_world_model(name):
            failed.append(name)
    for m in models:
        if m['name'] not in failed and not client.spawn(m['name'], m['uri'], pose_of(m['pose']), static=m['static']):
            failed.append(m['name'])
    took = time.monotonic() - start
    if failed:
        log.error('Task %s: %d of %d models failed in %.1f s: %s'
                  % (a.task, len(failed), len(models), took, ', '.join(failed)))
    else:
        log.info('Task %s: %d models spawned in %.1f s%s' % (
            a.task, len(models), took, ' (replacing %s)' % ', '.join(replaced) if replaced else ''))
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
