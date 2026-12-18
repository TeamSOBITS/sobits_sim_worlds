"""World reset node: the one reset service of a simulation, on simulation_interfaces/srv/ResetSimulation.

Moved from sobits_vla_tools (sobits_vla_common/world_reset_node.py, Team SOBITS, BSD-3-Clause) on 2026-12-08; it
also replaces scripts/random_world_manager.py. The behaviour of a reset is that node's, without presets:

Loads the task named by world_reset.task (sobits_sim_worlds config/tasks, <package>/<name> for a package's
config/tasks, or a task file; ADR 0003) and places every model of it -- position and orientation -- through
SceneResetter (SceneClient, simulation_interfaces, ADR 0002): spawn-or-teleport, random: objects drawn anew, and
remove = delete (Gazebo) or park (Isaac Sim, MuJoCo). Teleports run only when use_sim_time is true. The robot part
is optional: the reset pose is published straight to the joint controllers (no teleop node needed), the swerve
wheels are straightened, and the reset waits until the arm is still; none of it configured = the task only.

~/reset_simulation (simulation_interfaces/srv/ResetSimulation), by scope:
  SCOPE_DEFAULT, SCOPE_ALL, any scope with SCOPE_STATE   robot to its reset pose (when configured), then the task
                                                         re-drawn and placed (SceneResetter.reset)
  SCOPE_SPAWNED alone                                    the task's objects removed (SceneResetter.clear)
  SCOPE_TIME alone                                       RESULT_FEATURE_UNSUPPORTED (simulation time is not reset)
  result: RESULT_OK or RESULT_OPERATION_FAILED, the message in error_message (the names placed / removed are logged)
Blocking work runs on a ReentrantCallbackGroup under a MultiThreadedExecutor, so a reset never deadlocks the
executor; one reset at a time.

Parameters (none needs sobits_vla_*):

  world_reset.task             str     task name (sobits_sim_worlds config/tasks/<name>.yaml), <package>/<name>, or path
  world_reset.backend          str     simulator: 'auto' (default: the one whose services are up), or 'gz', 'isaac',
                                       'mujoco' to insist on one
  world_reset.asset_root       str     isaac: dir holding usd/ ('' = SOBITS_SIM_ASSET_ROOT or sobits_sim_worlds export/)
  world_reset.settle_s         float   wait after a reset
  world_reset.max_placement_tries int  redraws of a randomized pose that lands inside another model's radius
  world_reset.joint_states_topic str   absolute (the node may run un-namespaced)
  world_reset.still_eps_rad / still_hold_s / target_tol   when the arm counts as still at the reset pose
  world_reset.reset_pose.wait                     bool      wait for the arm to settle before the teleports
  world_reset.reset_pose.wait_s                   float     that wait's timeout
  world_reset.reset_pose.time_from_start          float
  world_reset.reset_pose.groups                   str[]     joint groups to pose (none: no robot re-pose)
  world_reset.reset_pose.<group>.topic            str       JointTrajectory topic
  world_reset.reset_pose.<group>.joints           str[]     joint names
  world_reset.reset_pose.<group>.positions        float[]   targets, same order
  world_reset.reset_pose.<group>.pose_topic       str       instead of joints: a floating hand's root target
                                                            (PoseStamped, the simulator's pose drive)
  world_reset.reset_pose.<group>.frame / root_frame / pose   its frame, the root link (TF), [x y z roll pitch yaw];
                                                            sent as a minimum-jerk path from the TF pose over
                                                            time_from_start, before the joint groups
  world_reset.straighten_wheels.cmd_vel_topic / joints / wait_s / tol_rad   ('' topic: not done)

  ros2 run sobits_sim_worlds world_reset_node.py --ros-args -p world_reset.task:=rcjo2025_arena_random -p use_sim_time:=true
  ros2 service call /world_reset_node/reset_simulation simulation_interfaces/srv/ResetSimulation "{scope: 2}"
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from threading import Lock
import time
import types
from typing import Any, Dict, Optional

FULL, CLEAR, UNSUPPORTED = 'reset', 'clear', 'unsupported'


def scope_action(scope: int) -> str:
    """What a ResetSimulation scope asks of this node: FULL (default 0, all 255, or any scope with STATE 2), CLEAR
    (SPAWNED 4 without STATE) or UNSUPPORTED (TIME 1 alone, or nothing this node knows)."""
    scope = int(scope)
    if scope == 0 or scope & 2:
        return FULL
    if scope & 4:
        return CLEAR
    return UNSUPPORTED


def wheels_straight(angles, tol: float) -> bool:
    """Return True when every steer angle is within tol of 0 or +-pi (flipped = straight)."""
    return all(abs((a + math.pi / 2) % math.pi - math.pi / 2) < tol for a in angles)


@dataclass
class P:
    """A parameter leaf of _SCHEMA: its default (the type ROS declares it with)."""
    default: Any
    description: str = ''


# Fixed-name params only. reset_pose groups are keyed by a list param resolved at runtime.
_SCHEMA = {
    'world_reset': {
        # Task file: a name in sobits_sim_worlds config/tasks/, <package>/<name> (e.g. sobits_vla_common/...) or a path.
        'task': P(''),
        'backend': P('auto'),
        'asset_root': P(''),
        'settle_s': P(0.5),
        # Redraw budget when a randomized pose lands inside another model's
        # radius. Exceeding it accepts an overlap rather than skipping a reset.
        'max_placement_tries': P(100),
        # Robot re-pose is published straight to the joint controllers from
        # this node's own parameters -- no dependency on a teleop node.
        'reset_pose': {
            'groups': P(['']),
            'time_from_start': P(3.0),
            # Trajectories are fire-and-forget, so wait out the motion before
            # teleporting onto a still-moving base.
            'wait_s': P(4.0),
            # False skips waiting for the arm to settle before teleporting --
            # faster, but a still-moving base gets shoved by arm reaction torque.
            'wait': P(True),
        },
        # Swerve steering is not part of the reset pose and keeps the last episode's
        # angle; a tiny forward cmd_vel turns the wheels straight. Empty topic disables.
        'straighten_wheels': {
            'cmd_vel_topic': P(''),
            'joints': P(['']),
            'wait_s': P(4.0),
            'tol_rad': P(0.05),
        },
        # Absolute: this node runs un-namespaced, so a relative name would
        # resolve to /joint_states where the robot publishes nothing.
        'joint_states_topic': P('/sobit_home/joint_states'),
        'still_eps_rad': P(0.002),
        'still_hold_s': P(0.4),
        # Max joint error to the reset pose before teleporting [rad / m].
        'target_tol': P(0.05),
    },
}


def declare_schema(node, schema, ns=''):
    """Declare every leaf of a schema: nested dicts build dotted names."""
    for key, value in schema.items():
        name = '{}.{}'.format(ns, key) if ns else key
        if isinstance(value, P):
            node.declare_parameter(name, value.default)
        else:
            declare_schema(node, value, name)


def read_schema(node, schema, ns=''):
    """The schema as nested SimpleNamespaces of the node's values. A str[] default of [''] stands for an empty list
    ('' items are dropped); a literal [] in a YAML (NOT_SET for rcl) reads as []."""
    out = types.SimpleNamespace()
    for key, value in schema.items():
        name = '{}.{}'.format(ns, key) if ns else key
        if not isinstance(value, P):
            setattr(out, key, read_schema(node, value, name))
            continue
        try:
            got = node.get_parameter(name).value
        except Exception as exc:
            if isinstance(value.default, list) and type(exc).__name__ == 'ParameterUninitializedException':
                got = []
            else:
                raise
        if isinstance(value.default, list) and all(isinstance(v, str) for v in value.default) \
                and isinstance(got, list):
            got = [v for v in got if v]
        setattr(out, key, got)
    return out


def _ros():
    """The ROS imports (kept out of module import, so scope_action / wheels_straight / _SCHEMA load without rclpy)."""
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import PoseStamped, Twist
    from rcl_interfaces.msg import ParameterDescriptor
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import JointState
    from simulation_interfaces.msg import Result
    from simulation_interfaces.srv import ResetSimulation
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    return types.SimpleNamespace(**{k: v for k, v in locals().items()})


def make_node(resetter_cls=None, **node_kwargs):
    """A WorldResetNode (rclpy must be initialised). resetter_cls replaces SceneResetter (tests pass a fake)."""
    ros = _ros()
    from sobits_sim_worlds.randomization.scene_reset import ResetResult, SceneResetter
    from sobits_sim_worlds.scene import spec as scene_spec
    from sobits_sim_worlds.sim_control import profiles as sim_profiles

    class WorldResetNode(ros.Node):

        def __init__(self) -> None:
            super().__init__('world_reset_node', **node_kwargs)
            self._cb_group = ros.ReentrantCallbackGroup()

            declare_schema(self, _SCHEMA)
            params = read_schema(self, _SCHEMA).world_reset

            self._settle_s = float(params.settle_s)
            self._pose_time_from_start = float(params.reset_pose.time_from_start)
            self._pose_wait_s = float(params.reset_pose.wait_s)
            self._pose_wait = bool(params.reset_pose.wait)
            self._joint_states_topic = str(params.joint_states_topic)
            self._still_eps = float(params.still_eps_rad)
            self._still_hold_s = float(params.still_hold_s)
            self._target_tol = float(params.target_tol)
            self._max_placement_tries = int(params.max_placement_tries)
            self._joint_lock = Lock()
            self._reset_lock = Lock()
            self._last_joint_positions: Optional[Dict[str, float]] = None
            if not str(params.task):
                raise RuntimeError(
                    'world_reset.task is unset -- name a task (sobits_sim_worlds config/tasks, <package>/<task> or a '
                    'task file), e.g. in a world_reset config (sobits_vla_common/config/world_reset_<robot>.yaml).'
                )
            self._scene = scene_spec.load(str(params.task))
            self._backend = str(params.backend)
            if self._backend != sim_profiles.AUTO and self._backend not in sim_profiles.PROFILES:
                raise RuntimeError('world_reset.backend must be auto or one of {}, got {!r}'.format(
                    sorted(sim_profiles.PROFILES), self._backend))

            # rclpy declares use_sim_time on every node; the launcher sets it.
            self._sim_enabled = bool(self.get_parameter('use_sim_time').value)

            self._resetter = (resetter_cls or SceneResetter)(
                self, self._backend, self._scene, asset_root=str(params.asset_root) or None,
                callback_group=self._cb_group, max_placement_tries=self._max_placement_tries,
            )

            self._pose_groups = self._load_reset_pose(params)
            self._init_straighten_wheels(params.straighten_wheels)
            if self._pose_groups:
                self.create_subscription(
                    ros.JointState,
                    self._joint_states_topic,
                    self._on_joint_states,
                    ros.QoSProfile(depth=10),
                    callback_group=self._cb_group,
                )

            self._reset_srv = self.create_service(
                ros.ResetSimulation,
                '~/reset_simulation',
                self._on_reset_simulation,
                callback_group=self._cb_group,
            )

            self.get_logger().info(
                'World reset node ready: backend={}, task={}, world={!r}, sim_enabled={}, '
                'reset_pose_groups={}.'.format(
                    self._backend, self._scene.name, self._scene.world, self._sim_enabled,
                    [g['name'] for g in self._pose_groups] or '<none>',
                )
            )

        def _load_reset_pose(self, params: Any) -> list:
            """Read the reset_pose block: one trajectory publisher per joint group."""
            groups = []
            for name in params.reset_pose.groups:
                # '' is the schema default: no robot to pose.
                if not name:
                    continue
                base = 'world_reset.reset_pose.{}'.format(name)
                self.declare_parameter(base + '.topic', '')
                self._declare_array(base + '.joints')
                self._declare_array(base + '.positions')
                self.declare_parameter(base + '.pose_topic', '')
                pose_topic = str(self.get_parameter(base + '.pose_topic').value)
                if pose_topic:
                    group = self._load_pose_group(name, base, pose_topic)
                    if group is not None:
                        groups.append(group)
                    continue
                topic = str(self.get_parameter(base + '.topic').value)
                joints = list(self.get_parameter(base + '.joints').value or [])
                positions = [
                    float(p) for p in (self.get_parameter(base + '.positions').value or [])
                ]
                if not topic or not joints:
                    self.get_logger().error(
                        'reset_pose group {!r}: topic or joints missing -- '
                        'skipping.'.format(name)
                    )
                    continue
                if len(joints) != len(positions):
                    self.get_logger().error(
                        'reset_pose group {!r}: {} joints but {} positions -- '
                        'skipping.'.format(name, len(joints), len(positions))
                    )
                    continue
                groups.append({
                    'name': name,
                    'joints': joints,
                    'positions': positions,
                    'pub': self.create_publisher(ros.JointTrajectory, topic, 10),
                })
            return groups

        def _load_pose_group(self, name: str, base: str, topic: str) -> Optional[dict]:
            """A floating hand's root target (pose_topic group); None when incomplete."""
            self.declare_parameter(base + '.frame', '')
            self.declare_parameter(base + '.root_frame', '')
            self._declare_array(base + '.pose')
            frame = str(self.get_parameter(base + '.frame').value)
            root = str(self.get_parameter(base + '.root_frame').value)
            pose = [float(v) for v in (self.get_parameter(base + '.pose').value or [])]
            if not frame or not root or len(pose) != 6:
                self.get_logger().error(
                    'reset_pose group {!r}: pose_topic needs frame, root_frame and a 6-value pose '
                    '-- skipping.'.format(name))
                return None
            if not hasattr(self, '_tf_buffer'):
                import tf2_ros
                self._tf_buffer = tf2_ros.Buffer()
                self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
            return {'name': name, 'frame': frame, 'root': root, 'pose': pose,
                    'pose_pub': self.create_publisher(ros.PoseStamped, topic, 10)}

        def _root_pose(self, group: dict):
            """The root's measured pose (position, quaternion xyzw) in the group frame, or None."""
            try:
                tr = self._tf_buffer.lookup_transform(
                    group['frame'], group['root'], ros.rclpy.time.Time()).transform
            except Exception:  # noqa: BLE001 -- tf2 raises several types
                return None
            return ([tr.translation.x, tr.translation.y, tr.translation.z],
                    [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])

        def _move_pose_groups(self) -> bool:
            """Floating hands to their reset roots: a minimum-jerk path from the TF pose, then a wait."""
            import numpy as np
            from scipy.spatial.transform import Rotation, Slerp

            groups = [g for g in self._pose_groups if 'pose_pub' in g]
            if not groups:
                return True
            paths = []
            for g in groups:
                cur = self._root_pose(g)
                goal_p = np.array(g['pose'][:3])
                goal_q = Rotation.from_euler('xyz', g['pose'][3:])
                if cur is None:
                    self.get_logger().warning(
                        'reset_pose {!r}: no TF {} -> {}; the target is sent directly.'.format(
                            g['name'], g['frame'], g['root']))
                    cur = (goal_p.tolist(), goal_q.as_quat().tolist())
                rots = Rotation.from_quat([cur[1], goal_q.as_quat()])
                paths.append((g, np.array(cur[0]), goal_p, Slerp([0.0, 1.0], rots)))
            dur, t0 = max(self._pose_time_from_start, 0.1), time.monotonic()
            while True:
                u = min(1.0, (time.monotonic() - t0) / dur)
                s = u * u * u * (u * (6.0 * u - 15.0) + 10.0)
                for g, p0, p1, slerp in paths:
                    msg = ros.PoseStamped()
                    msg.header.frame_id = g['frame']
                    msg.header.stamp = self.get_clock().now().to_msg()
                    p = p0 + (p1 - p0) * s
                    q = slerp([s]).as_quat()[0]
                    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in p)
                    (msg.pose.orientation.x, msg.pose.orientation.y,
                     msg.pose.orientation.z, msg.pose.orientation.w) = (float(v) for v in q)
                    g['pose_pub'].publish(msg)
                if u >= 1.0:
                    break
                time.sleep(1.0 / 30.0)
            deadline = time.monotonic() + max(self._pose_wait_s, 0.0)
            while self._pose_wait and time.monotonic() < deadline:
                errs = []
                for g, _, p1, _ in paths:
                    cur = self._root_pose(g)
                    errs.append(float('inf') if cur is None else float(np.linalg.norm(np.array(cur[0]) - p1)))
                if max(errs) < 0.01:
                    return True
                time.sleep(0.1)
            if self._pose_wait:
                self.get_logger().warning('Floating hands not at their reset roots after {:.1f}s.'.format(
                    self._pose_wait_s))
            return not self._pose_wait

        def _send_reset_pose(self) -> bool:
            """
            Publish the reset pose to the joint controllers; blocking until still.

            Self-contained: the trajectories come from this node's parameters, so
            no teleop node needs to be running. True when nothing is configured.
            """
            if not self._pose_groups:
                return True
            pose_ok = self._move_pose_groups()
            if not any('joints' in g for g in self._pose_groups):
                return pose_ok

            # One re-send: a stray controller command can preempt the first trajectory.
            for attempt in range(2):
                self._publish_reset_pose()
                if self._wait_until_still():
                    return pose_ok
            return False

        def _publish_reset_pose(self) -> None:
            stamp = ros.rclpy.time.Time().to_msg()
            for group in (g for g in self._pose_groups if 'joints' in g):
                traj = ros.JointTrajectory()
                traj.header.stamp = stamp
                traj.joint_names = group['joints']
                point = ros.JointTrajectoryPoint()
                point.positions = group['positions']
                point.velocities = [0.0] * len(group['positions'])
                point.time_from_start = ros.Duration(
                    sec=int(self._pose_time_from_start),
                    nanosec=int(
                        (self._pose_time_from_start % 1.0) * 1e9
                    ),
                )
                traj.points.append(point)
                group['pub'].publish(traj)
            self.get_logger().info(
                'Reset pose sent over {} joint group(s), {:.1f}s.'.format(
                    len(self._pose_groups), self._pose_time_from_start
                )
            )

        def _init_straighten_wheels(self, sw) -> None:
            self._wheel_joints = [j for j in sw.joints if j]
            self._wheel_wait_s = float(sw.wait_s)
            self._wheel_tol = float(sw.tol_rad)
            self._cmd_vel_pub = (
                self.create_publisher(ros.Twist, sw.cmd_vel_topic, 10)
                if sw.cmd_vel_topic and self._wheel_joints else None
            )

        def _straighten_wheels(self) -> bool:
            """
            Turn the swerve wheels straight before the teleport.

            The swerve controller re-publishes its own steering goal every cycle,
            so a direct steer command is overwritten; a 1e-4 m/s forward cmd_vel
            (translational mode) sets that goal to straight instead. Straight
            means 0 or pi: the controller may flip a wheel and drive it reversed.
            """
            if self._cmd_vel_pub is None:
                return True
            creep, stop = ros.Twist(), ros.Twist()
            creep.linear.x = 1e-4
            deadline = time.monotonic() + self._wheel_wait_s
            ok = False
            while time.monotonic() < deadline:
                self._cmd_vel_pub.publish(creep)
                time.sleep(0.1)
                with self._joint_lock:
                    cur = dict(self._last_joint_positions or {})
                angles = [cur[j] for j in self._wheel_joints if j in cur]
                if len(angles) == len(self._wheel_joints) and wheels_straight(angles, self._wheel_tol):
                    ok = True
                    break
            for _ in range(3):
                self._cmd_vel_pub.publish(stop)
                time.sleep(0.05)
            if not ok:
                self.get_logger().warning(
                    'Wheels not straight after {:.1f}s.'.format(self._wheel_wait_s)
                )
            return ok

        def _on_joint_states(self, msg) -> None:
            # Keyed by name: several controllers publish this topic with the same
            # joints in different orders, so index-wise comparison is meaningless.
            with self._joint_lock:
                self._last_joint_positions = dict(zip(msg.name, msg.position))

        def _wait_until_still(self) -> bool:
            """
            Block until the arm stops moving, so the teleport lands on a still base.

            The pose service returns as soon as the trajectory is published, and a
            fixed sleep either wastes time or fires mid-motion. Poll joint_states
            and return once every joint has held position across two samples.

            Skipped entirely when reset_pose.wait is False (or the timeout is
            non-positive), so the reset proceeds without settling the arm.
            """
            if not self._pose_wait or self._pose_wait_s <= 0.0:
                return True
            deadline = time.monotonic() + self._pose_wait_s
            target = {j: p for g in self._pose_groups if 'joints' in g
                      for j, p in zip(g['joints'], g['positions'])}
            prev = None
            still_since = None
            while time.monotonic() < deadline:
                time.sleep(0.1)
                with self._joint_lock:
                    cur = dict(self._last_joint_positions or {})
                if not cur:
                    continue
                shared = cur.keys() & prev.keys() if prev else set()
                # Still alone passes before the trajectory starts, or after a stray
                # command preempts it: also require the pose to be reached.
                at_target = all(
                    abs(cur[j] - p) < self._target_tol for j, p in target.items() if j in cur
                )
                if shared and at_target:
                    moved = max(abs(cur[j] - prev[j]) for j in shared)
                    if moved < self._still_eps:
                        if still_since is None:
                            still_since = time.monotonic()
                        elif time.monotonic() - still_since >= self._still_hold_s:
                            return True
                    else:
                        still_since = None
                prev = cur
            self.get_logger().warning(
                'Robot not at the reset pose after {:.1f}s.'.format(self._pose_wait_s)
            )
            return False

        def _declare_array(self, name: str) -> None:
            """Declare an array param that may be absent; [] alone carries no type."""
            self.declare_parameter(
                name, None, ros.ParameterDescriptor(dynamic_typing=True)
            )

        def _on_reset_simulation(self, request, response):
            action = scope_action(request.scope)
            if action == UNSUPPORTED:
                response.result.result = ros.Result.RESULT_FEATURE_UNSUPPORTED
                response.result.error_message = (
                    'scope {} is not supported: SCOPE_STATE / SCOPE_DEFAULT / SCOPE_ALL reset the robot and the '
                    'task, SCOPE_SPAWNED removes the task\'s objects; simulation time is not reset.'.format(
                        request.scope))
                return response
            # One reset at a time: concurrent callers would interleave set_pose
            # calls and each would see the other's teleports as failures.
            with self._reset_lock:
                ok, message = self._reset_once() if action == FULL else self._clear_once()
            response.result.result = ros.Result.RESULT_OK if ok else ros.Result.RESULT_OPERATION_FAILED
            response.result.error_message = message
            return response

        def _reset_once(self):
            # Pose BEFORE the teleports: arm reaction torque shoves the brake-less
            # mobile base, so posing afterwards would push it off the target.
            pose_ok = self._send_reset_pose()
            pose_ok = self._straighten_wheels() and pose_ok

            if self._sim_enabled:
                result = self._resetter.reset()
                self.get_logger().info(
                    'World reset (task={!r}): {} Placed: {}'.format(
                        self._scene.name, result.message, ', '.join(result.models_reset) or 'none')
                )
            else:
                result = ResetResult(True, 'Sim disabled -- no teleports.')

            if self._settle_s > 0.0:
                time.sleep(self._settle_s)

            message = result.message
            if not pose_ok:
                message += ' Reset pose failed.'
            return result.success and pose_ok, message

        def _clear_once(self):
            if not self._sim_enabled:
                return True, 'Sim disabled -- nothing removed.'
            result = self._resetter.clear()
            self.get_logger().info(
                'World clear (task={!r}): {} Removed: {}'.format(
                    self._scene.name, result.message, ', '.join(result.models_reset) or 'none')
            )
            return result.success, result.message

    return WorldResetNode()


def main(args: Optional[Any] = None) -> None:
    ros = _ros()
    ros.rclpy.init(args=args)
    node = make_node()
    # A reset callback blocks for seconds; the spare threads keep joint_states
    # and the service reply flowing while it does.
    executor = ros.MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if ros.rclpy.ok():
            ros.rclpy.shutdown()


if __name__ == '__main__':
    main()
