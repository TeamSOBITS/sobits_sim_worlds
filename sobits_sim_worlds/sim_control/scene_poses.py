"""ScenePoses: world poses of a task's models and robots in whichever simulator runs, for scoring and logging.

  poses = ScenePoses(node, uris={'cup': 'model://cup'}, robots=('sobit_home',), callback_group=cb)
  poses('cup')         -> {'x', 'y', 'z', 'roll', 'pitch', 'yaw'}, None when unknown or the simulator does not answer
  poses('sobit_home')  -> the robot's ground truth (Isaac, MuJoCo: <robot>/<profile.ground_truth> Odometry; a state
                          query inside an Isaac articulation breaks ros2_control) or its entity state (Gazebo)

Models are read through SceneClient (simulator auto-detected); uris let Isaac read a model's rigid body. Calls block
like SceneClient's, so the node must be spun by an executor in another thread.
"""
import math
from threading import Lock

from sobits_sim_worlds.sim_control.scene_client import SceneClient


def pose_dict(x, y, z, qx, qy, qz, qw):
    """Position and quaternion -> {x, y, z, roll, pitch, yaw}."""
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return {'x': x, 'y': y, 'z': z, 'roll': roll, 'pitch': pitch, 'yaw': yaw}


class ScenePoses:
    def __init__(self, node, uris=None, robots=(), client=None, callback_group=None, timeout_s=1.5):
        self.node = node
        self.client = client or SceneClient(node, callback_group=callback_group, timeout_s=timeout_s)
        self._uris = dict(uris or {})
        self._robots = set(robots)
        self._cb = callback_group
        self._ready = False
        self._lock = Lock()
        self._odom = {}
        self._subs = []

    def _setup(self):
        """On first use, once the simulator is known: model bodies, robot ground-truth subscriptions."""
        if self._ready:
            return
        for name, uri in self._uris.items():
            self.client.register(name, uri)
        topic = self.client.profile.ground_truth
        if topic:
            from nav_msgs.msg import Odometry
            for robot in self._robots:
                self._subs.append(self.node.create_subscription(
                    Odometry, '/%s/%s' % (robot, topic), lambda m, r=robot: self._on_odom(r, m), 5,
                    callback_group=self._cb))
        self._ready = True

    def _on_odom(self, robot, msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        with self._lock:
            self._odom[robot] = pose_dict(p.x, p.y, p.z, o.x, o.y, o.z, o.w)

    def __call__(self, name):
        self._setup()
        if name in self._robots and self._subs:
            with self._lock:
                return dict(self._odom[name]) if name in self._odom else None
        pose = self.client.get_pose(name)
        return None if pose is None else pose_dict(*pose)
