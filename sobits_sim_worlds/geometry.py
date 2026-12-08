"""Poses and rotations shared by the package (standard library only).

One order everywhere in here: quaternions are (x, y, z, w), as in ROS messages. MuJoCo and USD write (w, x, y, z):
convert at that edge with to_wxyz / from_wxyz instead of writing another implementation. Roll / pitch / yaw are
radians about fixed X, Y, Z axes (SDF, URDF and the scene files).
"""
import math

POSE_FIELDS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')  # the order of an SDF <pose> and of every pose dict


def quat_from_rpy(roll, pitch, yaw):
    """(x, y, z, w) of the roll-pitch-yaw rotation."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def qmul(a, b):
    """Hamilton product a * b of two (x, y, z, w) quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def qconj(q):
    """Conjugate (the inverse of a unit quaternion), (x, y, z, w)."""
    return (-q[0], -q[1], -q[2], q[3])


def rotate(q, v):
    """Vector v rotated by the (x, y, z, w) quaternion q."""
    x, y, z, _ = qmul(qmul(q, (v[0], v[1], v[2], 0.0)), qconj(q))
    return (x, y, z)


def to_wxyz(q):
    return (q[3], q[0], q[1], q[2])


def from_wxyz(q):
    return (q[1], q[2], q[3], q[0])


def parse_pose(text):
    """An SDF <pose> 'x y z roll pitch yaw' as a list of 6 floats (missing values are 0; None or '' is the origin)."""
    pose = [float(v) for v in (text or '').split()][:6]
    return pose + [0.0] * (6 - len(pose))
