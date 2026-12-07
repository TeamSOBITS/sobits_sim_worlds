"""simulation_interfaces for MuJoCo (ADR 0002) on top of mujoco_ros2_control, for SceneClient(node, 'mujoco').

Entities come from the scene MJCF (mujoco.entities): the robot, the world's free bodies and the pool objects.

  get_entities          the robot, the world's free bodies and the spawned pool objects (filters.filter: regex)
  get_entity_state      robot: its fixed pose; free bodies: <ns>/free_joints/free_joint_states (FreeJointStatePublisher
                        plugin with these bodies, mujoco.plugins); pool objects: the model pose, as Gazebo reports it
  set_entity_state      free bodies -> <ns>/controller_manager/set_free_joint_state (pose, zero twist);
                        robot: RESULT_FEATURE_UNSUPPORTED (fixed base)
  spawn_entity          a parked free body named `name` (a pool object's uri model://<m>, simready://<m> or
                        toxsam://<m> must match its model): teleported in;
                        allow_renaming: the first parked pool object of model <m>; a present name: NAME_NOT_UNIQUE
  delete_entity         parks the body in its slot (sim_control.profiles.park_pose)
  reset_simulation      <ns>/controller_manager/reset_world to the keyframe (default home): pool objects parked again
  get_simulator_features

--yubi adds what the YUBI MuJoCo eval needs from export/_staging_mujoco/sim_shim.py, so this server replaces it:
identity ground-truth odometry on /<ns>/isaac/ground_truth, /isaac_sim/set_robot_state and robot set_entity_state as
no-ops, spawn of an unknown name answering OK (static visuals live in the world MJCF), and the reset watchdog (reset
trajectories that leave a group off its target for WATCH_S of sim time reset the sim to the keyframe).

  ros2 run sobits_sim_worlds mujoco_sim_server.py --scene <scene_<ns>.xml> [--ns NS] [--prefix /sim] [--yubi]
"""
import argparse
import re
import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped, TwistStamped
from mujoco_ros2_control_msgs.msg import FreeJointState, FreeJointStateArray
from mujoco_ros2_control_msgs.srv import ResetWorld, SetFreeJointState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from simulation_interfaces.msg import Result, SimulatorFeatures, SpawnResult
from simulation_interfaces.srv import (DeleteEntity, GetEntities, GetEntityState, GetSimulatorFeatures,
                                       ResetSimulation, SetEntityState, SpawnEntity)
from trajectory_msgs.msg import JointTrajectory

from sobits_sim_worlds.mujoco import entities as E
from sobits_sim_worlds.sim_control.profiles import pool_model
from sobits_sim_worlds.sim_control.scene_client import from_pose, to_pose

YUBI_GROUPS = ('arm_left', 'arm_right', 'hand_left', 'hand_right', 'head', 'body')
WATCH_S, TOL, RESET_TRAJ_S = 4.0, 0.03, 2.5


def entity_name(entity):
    """'/cup/body', '/cup', 'cup' -> 'cup' (Isaac-style paths accepted)."""
    parts = [p for p in entity.split('/') if p]
    return parts[0] if parts else ''


def _result(res, code, message=''):
    res.result.result = code
    res.result.error_message = message
    return res


class SimServer(Node):
    def __init__(self, scene_path, ns=None, prefix='', keyframe='home', yubi=False):
        super().__init__('mujoco_sim_server', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.scene = E.read(scene_path)
        self.ns = ns or self.scene.robot
        self.keyframe, self.yubi = keyframe, yubi
        self.lock = threading.Lock()
        self.present = self.scene.initially_present()
        self.poses = {}  # body name -> (body pose, stamp)
        cb = ReentrantCallbackGroup()
        pre = prefix.rstrip('/')
        cm = f'/{self.ns}/controller_manager'
        self.set_free = self.create_client(SetFreeJointState, f'{cm}/set_free_joint_state', callback_group=cb)
        self.reset_world = self.create_client(ResetWorld, f'{cm}/reset_world', callback_group=cb)
        self.create_subscription(FreeJointStateArray, f'/{self.ns}/free_joints/free_joint_states', self.on_free, 10,
                                 callback_group=cb)
        for srv, name, handler in (
                (GetEntities, 'get_entities', self.get_entities),
                (GetEntityState, 'get_entity_state', self.get_state),
                (SetEntityState, 'set_entity_state', self.set_state),
                (SpawnEntity, 'spawn_entity', self.spawn),
                (DeleteEntity, 'delete_entity', self.delete),
                (ResetSimulation, 'reset_simulation', self.reset),
                (GetSimulatorFeatures, 'get_simulator_features', self.features)):
            self.create_service(srv, f'{pre}/{name}', handler, callback_group=cb)
        if yubi:
            self._yubi_extras(cb)
        pool = [e.name for e in self.scene.entities.values() if e.pooled]
        self.get_logger().info(f'MuJoCo simulation_interfaces up for {self.ns}: free bodies '
                               f'{sorted(self.present)}, pool {pool}{" (yubi extras)" if yubi else ""}')

    # ------------------------------------------------------------------ simulator calls
    def on_free(self, msg):
        with self.lock:
            for f in msg.free_joints:
                self.poses[f.name] = (from_pose(f.pose.pose), msg.header.stamp)

    def _teleport(self, entity, pose):
        """Set an entity's model pose with zero twist; (ok, message)."""
        if not self.set_free.wait_for_service(timeout_sec=2.0):
            return False, 'set_free_joint_state unavailable'
        body = E.body_pose(entity, pose)
        fj = FreeJointState(name=entity.name, pose=PoseStamped(), twist=TwistStamped())
        fj.pose.pose = to_pose(body)
        res = self._wait(self.set_free.call_async(SetFreeJointState.Request(free_joints=[fj])))
        if res is None or not res.success:
            return False, 'set_free_joint_state timed out' if res is None else res.message
        with self.lock:
            self.poses[entity.name] = (body, self.get_clock().now().to_msg())
        return True, ''

    def _wait(self, future, timeout_s=5.0):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        return future.result() if done.wait(timeout_s) else None

    # ------------------------------------------------------------------ services
    def get_entities(self, req, res):
        with self.lock:
            names = [self.scene.robot] + sorted(self.present)
        pattern = req.filters.filter
        if pattern:
            try:
                names = [n for n in names if re.search(pattern, n)]
            except re.error as e:
                return _result(res, Result.RESULT_OPERATION_FAILED, f'bad filter {pattern!r}: {e}')
        res.entities = names
        return _result(res, Result.RESULT_OK)

    def get_state(self, req, res):
        name = entity_name(req.entity)
        res.state.header.frame_id = 'world'
        if name == self.scene.robot:
            res.state.pose = to_pose(self.scene.robot_pose)
            return _result(res, Result.RESULT_OK)
        with self.lock:
            got = self.poses.get(name) if name in self.present else None
        if got is None:
            why = 'not in the scene' if name not in self.present else 'no free-joint state yet'
            return _result(res, Result.RESULT_NOT_FOUND, f'{req.entity!r}: {why}')
        res.state.header.stamp = got[1]
        res.state.pose = to_pose(E.model_pose(self.scene.entities[name], got[0]))
        return _result(res, Result.RESULT_OK)

    def set_state(self, req, res):
        name = entity_name(req.entity)
        if name == self.scene.robot:
            if self.yubi:
                return _result(res, Result.RESULT_OK)
            return _result(res, Result.RESULT_FEATURE_UNSUPPORTED, 'the robot base is fixed in MuJoCo')
        if name not in self.present:
            return _result(res, Result.RESULT_NOT_FOUND, f'unknown entity {req.entity!r}')
        ok, msg = self._teleport(self.scene.entities[name], from_pose(req.state.pose))
        return _result(res, Result.RESULT_OK if ok else Result.RESULT_OPERATION_FAILED, msg)

    def spawn(self, req, res):
        name, model = entity_name(req.name), pool_model(req.uri)
        res.entity_name = name
        with self.lock:
            taken = name == self.scene.robot or name in self.present
            entity = self.scene.entities.get(name)
            if taken and not req.allow_renaming:
                return _result(res, SpawnResult.NAME_NOT_UNIQUE, f'{name!r} is in the scene')
            if (taken or entity is None) and req.allow_renaming and model:
                entity = next((e for e in self.scene.of_model(model) if e.name not in self.present), None)
            if entity is None:
                if self.yubi:
                    return _result(res, Result.RESULT_OK)
                return _result(res, Result.RESULT_OPERATION_FAILED,
                               f'{name!r} ({req.uri}) is not a free body of the scene '
                               '(add it with mujoco_scene.py --object)')
            if entity.pooled and model and model != entity.model:
                return _result(res, Result.RESULT_OPERATION_FAILED,
                               f'pool object {entity.name!r} is a {entity.model}, not {model}')
        ok, msg = self._teleport(entity, from_pose(req.initial_pose.pose))
        if not ok:
            return _result(res, Result.RESULT_OPERATION_FAILED, msg)
        with self.lock:
            self.present.add(entity.name)
        res.entity_name = entity.name
        return _result(res, Result.RESULT_OK)

    def delete(self, req, res):
        name = entity_name(req.entity)
        if name == self.scene.robot:
            return _result(res, Result.RESULT_FEATURE_UNSUPPORTED, 'the robot cannot be deleted')
        if name not in self.present:
            return _result(res, Result.RESULT_NOT_FOUND, f'unknown entity {req.entity!r}')
        entity = self.scene.entities[name]
        ok, msg = self._teleport(entity, E.park(entity))
        if not ok:
            return _result(res, Result.RESULT_OPERATION_FAILED, msg)
        with self.lock:
            self.present.discard(name)
        return _result(res, Result.RESULT_OK)

    def reset(self, req, res):
        ok, msg = self._reset_world()
        if ok:
            with self.lock:
                self.present = self.scene.initially_present()
                self.poses.clear()
        return _result(res, Result.RESULT_OK if ok else Result.RESULT_OPERATION_FAILED, msg)

    def _reset_world(self):
        if not self.reset_world.wait_for_service(timeout_sec=2.0):
            return False, 'reset_world unavailable'
        res = self._wait(self.reset_world.call_async(ResetWorld.Request(keyframe=self.keyframe)), 10.0)
        if res is None:
            return False, 'reset_world timed out'
        return res.success, '' if res.success else res.message

    def features(self, req, res):
        f = SimulatorFeatures
        res.features.features = [f.SPAWNING, f.DELETING, f.ENTITY_STATE_GETTING, f.ENTITY_STATE_SETTING,
                                 f.SIMULATION_RESET]
        res.features.spawn_formats = ['model://']
        res.features.custom_info = 'MuJoCo: spawn and delete move pool objects compiled into the scene'
        return res

    # ------------------------------------------------------------------ YUBI eval extras (sim_shim.py)
    def _yubi_extras(self, cb):
        self.create_service(SetEntityState, '/isaac_sim/set_robot_state',
                            lambda req, res: _result(res, Result.RESULT_OK), callback_group=cb)
        self.odom = self.create_publisher(Odometry, f'/{self.ns}/isaac/ground_truth', 10)
        self.create_timer(0.02, self._pub_odom, callback_group=cb)
        self.joints, self.pending = {}, {}
        self.create_subscription(JointState, f'/{self.ns}/joint_states', self._on_js, 20, callback_group=cb)
        for g in YUBI_GROUPS:
            self.create_subscription(JointTrajectory, f'/{self.ns}/{g}_position_controller/joint_trajectory',
                                     lambda msg, g=g: self._on_traj(g, msg), 10, callback_group=cb)
        self.create_timer(0.1, self._watch, callback_group=cb)

    def _pub_odom(self):
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id, o.child_frame_id = 'world', 'base_footprint'
        o.pose.pose.orientation.w = 1.0
        self.odom.publish(o)

    def _on_js(self, msg):
        with self.lock:
            self.joints.update(zip(msg.name, msg.position))

    def _on_traj(self, group, msg):
        pt = msg.points[-1] if msg.points else None
        if pt is None or pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 < RESET_TRAJ_S:
            return  # not a reset trajectory (policy / chain setpoints)
        with self.lock:
            self.pending[group] = (self.get_clock().now().nanoseconds * 1e-9, dict(zip(msg.joint_names, pt.positions)))

    def _watch(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        with self.lock:
            if not self.pending:
                return
            t0 = min(t for t, _ in self.pending.values())
            off = {j: abs(self.joints.get(j, 1e9) - q) for _, tg in self.pending.values() for j, q in tg.items()}
            if max(off.values()) < TOL:
                self.pending.clear()
                return
            if now - t0 < WATCH_S:
                return
            worst = max(off, key=off.get)
            self.pending.clear()
        self.get_logger().warning(f'reset pose not reached after {WATCH_S:.0f} s ({worst} off {off[worst]:.3f} rad): '
                                  f'resetting the sim to keyframe {self.keyframe}')
        if self.reset_world.wait_for_service(timeout_sec=2.0):
            self.reset_world.call_async(ResetWorld.Request(keyframe=self.keyframe))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--scene', required=True, help='scene MJCF written by mujoco.scene (scene_<ns>.xml)')
    ap.add_argument('--ns', help='robot namespace (default: the scene\'s robot)')
    ap.add_argument('--prefix', default='', help='service namespace (default: root, as Isaac)')
    ap.add_argument('--keyframe', default='home')
    ap.add_argument('--yubi', action='store_true', help='YUBI eval extras (sim_shim.py replacement)')
    args, ros_args = ap.parse_known_args(argv)
    rclpy.init(args=ros_args)
    node = SimServer(args.scene, args.ns, args.prefix, args.keyframe, args.yubi)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
