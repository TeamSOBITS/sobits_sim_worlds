#!/usr/bin/env python3
"""Random objects (config/object_catalog.yaml) on the furniture of a running Gazebo world, as free bodies:
/random_world/regenerate and /random_world/clear (Trigger).
The objects are drawn from the random: block of a task (parameter task, <task>[:<preset>]; empty: <base_world>_random
when it exists, else every default surface of the world, worldgen.placement), on the furniture where Gazebo has it
now; seed / object_count override the block's (empty / -1: the task's). The manager tracks what it spawned, and the
objects of initial_task (the task random_world.launch.py started Gazebo with) whose names start with object_prefix_.
Spawn, delete and pause go through simulation_interfaces on ros_gz_sim gzserver (SceneClient 'gz')."""

import sys
import time
import threading
from pathlib import Path
from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.msg import SetParametersResult

from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.geometry import in_frame  # noqa: E402
from sobits_sim_worlds.scene import spec  # noqa: E402
from sobits_sim_worlds.sim_control.scene_client import SceneClient, from_pose  # noqa: E402
from sobits_sim_worlds.worldgen.placement import DEFAULT_PREFIX  # noqa: E402
from sobits_sim_worlds.worldgen.runtime import build_pose, build_spawn_sdf  # noqa: E402


class RandomWorldManager(Node):
    def __init__(self):
        super().__init__('random_world_manager')
        self._client_callback_group = ReentrantCallbackGroup()
        self._service_callback_group = ReentrantCallbackGroup()

        self.declare_parameter('world_name', 'default')
        self.declare_parameter('base_world', '')
        self.declare_parameter('task', '')
        self.declare_parameter('initial_task', '')
        self.declare_parameter('seed', '')
        self.declare_parameter('object_count', -1)
        self.declare_parameter('object_prefix', DEFAULT_PREFIX)
        self.declare_parameter('pause_physics_during_reconfigure', True)
        self.declare_parameter('spawn_on_start', False)

        self._world_name = self.get_parameter('world_name').value
        self._base_world = self.get_parameter('base_world').value
        self._task = self.get_parameter('task').value
        self._object_prefix = self.get_parameter('object_prefix').value
        self._pause_physics = bool(self.get_parameter('pause_physics_during_reconfigure').value)
        self._spawn_on_start = bool(self.get_parameter('spawn_on_start').value)
        self._seed_text = str(self.get_parameter('seed').value or '').strip()
        self._object_count = int(self.get_parameter('object_count').value)
        self._current_layout = self._initial_specs(self.get_parameter('initial_task').value)
        self._reconfigure_lock = threading.Lock()
        self.add_on_set_parameters_callback(self._on_parameter_update)
        self._startup_timer = None

        self._scene = SceneClient(self, 'gz', callback_group=self._client_callback_group)

        self.create_service(
            Trigger,
            '/random_world/regenerate',
            self._handle_regenerate_trigger,
            callback_group=self._service_callback_group,
        )
        self.create_service(
            Trigger,
            '/sobits_sim_worlds/change_world',
            self._handle_regenerate_trigger,
            callback_group=self._service_callback_group,
        )
        self.create_service(
            Trigger,
            '/random_world/clear',
            self._handle_clear_trigger,
            callback_group=self._service_callback_group,
        )

        self.get_logger().info(
            f'Random world manager ready for world={self._world_name!r}, '
            f'tracking {len(self._current_layout)} random entities.'
        )

        if self._spawn_on_start and not self._current_layout:
            self._startup_timer = self.create_timer(1.0, self._handle_startup_spawn)

    def _on_parameter_update(self, params):
        updated_seed = self._seed_text
        updated_object_count = self._object_count
        updated_pause = self._pause_physics
        updated_spawn_on_start = self._spawn_on_start

        for param in params:
            if param.name == 'seed':
                updated_seed = str(param.value or '').strip()
                if updated_seed:
                    try:
                        int(updated_seed)
                    except ValueError:
                        return SetParametersResult(
                            successful=False,
                            reason='seed must be empty or an integer string',
                        )
            elif param.name == 'object_count':
                try:
                    updated_object_count = int(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='object_count must be an integer',
                    )
                if updated_object_count < -1:
                    return SetParametersResult(
                        successful=False,
                        reason="object_count must be >= 0 (or -1: the task's count)",
                    )
            elif param.name == 'pause_physics_during_reconfigure':
                updated_pause = bool(param.value)
            elif param.name == 'spawn_on_start':
                updated_spawn_on_start = bool(param.value)

        self._seed_text = updated_seed
        self._object_count = updated_object_count
        self._pause_physics = updated_pause
        self._spawn_on_start = updated_spawn_on_start
        return SetParametersResult(successful=True)

    def _initial_specs(self, path):
        """The objects Gazebo was started with: the models of the task file random_world.launch.py wrote whose names
        start with <object_prefix>_, as spawn specs at their nominal poses."""
        if not path or not Path(path).is_file():
            return []
        scene = spec.load(path)
        entries = [e for e in scene.presets[scene.preset_name()]['models']
                   if e['name'].startswith(self._object_prefix + '_') and e.get('uri')]
        return self._specs(scene, entries, live=False)

    def _specs(self, scene, entries, live=True):
        """Task model entries as spawn specs {name, uri, pose (x, y, z, yaw) in the world, static}; an on_surface pose
        is turned into the world where Gazebo has that furniture now (live), else where the layout has it."""
        out = []
        for e in entries:
            pose = e['pose']
            if e.get('on'):
                pose = in_frame(scene.frame(e['on'], live=self._scene.get_pose(e['on']['model']) if live else None),
                                pose)
            out.append({'name': e['name'], 'uri': e['uri'], 'pose': (pose['x'], pose['y'], pose['z'], pose['yaw']),
                        'static': bool(e.get('static'))})
        return out

    def _handle_startup_spawn(self):
        if self._startup_timer is not None:
            self._startup_timer.cancel()
            self._startup_timer = None
        try:
            new_layout = self._regenerate_impl(
                seed=self._current_seed_value(),
                object_count=self._object_count,
                pause_physics=self._pause_physics,
            )
            self.get_logger().info(
                f'Spawned {len(new_layout)} random entities during startup attach mode.'
            )
        except Exception as exc:
            self.get_logger().error(f'Failed startup random world spawn: {exc}')

    def _current_seed_value(self):
        if self._seed_text == '':
            return None
        return int(self._seed_text)

    def _wait_for_gazebo_services(self, timeout_sec=10.0):
        deadline = time.monotonic() + timeout_sec
        while self._scene.entities() is None:
            if not rclpy.ok() or time.monotonic() > deadline:
                raise RuntimeError(
                    f'Gazebo simulation_interfaces (/gzserver) not available for world {self._world_name!r}.'
                )
            time.sleep(0.5)

    def _set_paused(self, paused):
        if not self._scene.set_paused(paused):
            raise RuntimeError(f'Gazebo rejected pause={paused} request.')

    def _delete_layout(self, layout_specs, ignore_missing=True):
        deleted_names = []
        failures = []
        for spec in layout_specs:
            if self._scene.remove(spec['name']):
                deleted_names.append(spec['name'])
            else:
                failures.append(spec['name'])

        if failures and not ignore_missing:
            raise RuntimeError(f'Failed to delete entities: {", ".join(failures)}')
        return deleted_names, failures

    def _spawn_layout(self, layout_specs):
        spawned_names = []
        for spec in layout_specs:
            x, y, z, yaw = spec['pose']
            if spec['uri'].startswith(('model://', 'fuel://', 'http')):  # its SDF, as a free body (or static)
                sdf = build_spawn_sdf(spec['uri'], spec['name'], is_static=spec.get('static', False))
                done = self._scene.spawn(spec['name'], '', from_pose(build_pose(x, y, z, yaw)), resource_string=sdf)
            else:  # primitive://, simready://, toxsam://: built for Gazebo on first use
                done = self._scene.spawn(spec['name'], spec['uri'], from_pose(build_pose(x, y, z, yaw)))
            if not done:
                raise RuntimeError(f'Failed to spawn entity {spec["name"]!r}.')
            spawned_names.append(spec['name'])
        return spawned_names

    def _regenerate_impl(self, seed, object_count, pause_physics):
        self._wait_for_gazebo_services()

        with self._reconfigure_lock:
            previous_layout = deepcopy(self._current_layout)
            if pause_physics:
                self._set_paused(True)

            new_layout = []
            spawned_new_layout = []
            try:
                self._delete_layout(previous_layout, ignore_missing=True)
                scene, preset = spec.random_task(self._task, self._base_world)
                entries = scene.random_entries(preset, live_fn=self._scene.get_pose,
                                               count=None if object_count < 0 else object_count, seed=seed,
                                               prefix=self._object_prefix)
                new_layout = self._specs(scene, entries)
                spawned_new_layout = self._spawn_layout(new_layout)
                self._current_layout = new_layout
                self._object_count = object_count
                self._seed_text = '' if seed is None else str(seed)
                return new_layout
            except Exception as exc:
                self.get_logger().error(f'Regeneration failed, attempting rollback: {exc}')
                try:
                    if spawned_new_layout:
                        partial_specs = [
                            spec for spec in new_layout
                            if spec['name'] in set(spawned_new_layout)
                        ]
                        self._delete_layout(partial_specs, ignore_missing=True)
                    if previous_layout:
                        self._spawn_layout(previous_layout)
                        self._current_layout = previous_layout
                except Exception as rollback_exc:
                    self.get_logger().error(f'Rollback failed: {rollback_exc}')
                raise
            finally:
                if pause_physics:
                    try:
                        self._set_paused(False)
                    except Exception as exc:
                        self.get_logger().warning(f'Failed to resume physics after reconfigure: {exc}')

    def _clear_impl(self, pause_physics):
        self._wait_for_gazebo_services()
        with self._reconfigure_lock:
            previous_layout = deepcopy(self._current_layout)
            if pause_physics:
                self._set_paused(True)
            try:
                deleted_names, failures = self._delete_layout(previous_layout, ignore_missing=True)
                self._current_layout = []
                return deleted_names, failures
            finally:
                if pause_physics:
                    try:
                        self._set_paused(False)
                    except Exception as exc:
                        self.get_logger().warning(f'Failed to resume physics after clear: {exc}')

    def _handle_regenerate_trigger(self, _request, response):
        try:
            new_layout = self._regenerate_impl(
                seed=self._current_seed_value(),
                object_count=self._object_count,
                pause_physics=self._pause_physics,
            )
            response.success = True
            response.message = ','.join(spec['name'] for spec in new_layout)
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _handle_clear_trigger(self, _request, response):
        try:
            deleted_names, failures = self._clear_impl(self._pause_physics)
            response.success = True
            response.message = (
                f'Removed {len(deleted_names)} random entities.'
                + (f' Failures: {", ".join(failures)}' if failures else '')
            )
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = RandomWorldManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
