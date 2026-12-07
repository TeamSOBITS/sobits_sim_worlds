"""Gazebo's own gz-transport services, for the one thing gzserver's simulation_interfaces gets wrong.

ros_gz_sim gzserver's set_entity_state (1.0.22) leaves a persistent velocity command on the model: a teleported object
stops falling (0.6 m -> 0.52 m after 2 s) and a robot's wheels slip afterwards. Gazebo's /world/<world>/set_pose moves
the model without one. Both run in the gz-transport partition of the caller ($GZ_PARTITION); no ROS bridge is needed.

  set_pose('box', (1, 0, 0.5, 0, 0, 0, 1))      # world found from its /world/<name>/set_pose service
"""
import re

_SET_POSE = re.compile(r'^/world/([^/]+)/set_pose$')


def worlds(node=None):
    """Names of the running Gazebo worlds (normally one)."""
    from gz.transport13 import Node
    node = node or Node()
    return sorted({m.group(1) for s in node.service_list() if (m := _SET_POSE.match(s))})


def world(node=None):
    """The one running Gazebo world; RuntimeError when none or several are running."""
    found = worlds(node)
    if len(found) != 1:
        raise RuntimeError('expected one running Gazebo world, found %s' % (found or 'none'))
    return found[0]


def set_pose(name, pose, world_name=None, timeout_ms=3000, node=None):
    """Teleport model `name` to pose (x, y, z[, qx, qy, qz, qw]) through /world/<world>/set_pose; True when Gazebo
    accepts it (False also for an unknown model)."""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node
    node = node or Node()
    x, y, z, *q = [float(v) for v in pose]
    qx, qy, qz, qw = q if q else (0.0, 0.0, 0.0, 1.0)
    req = Pose(name=name)
    req.position.x, req.position.y, req.position.z = x, y, z
    req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = qx, qy, qz, qw
    ok, rep = node.request('/world/%s/set_pose' % (world_name or world(node)), req, Pose, Boolean, timeout_ms)
    return bool(ok and rep.data)
