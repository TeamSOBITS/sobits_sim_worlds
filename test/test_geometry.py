"""geometry.py: the package's one pose parser and rotation maths, (x, y, z, w) quaternions."""
import math

import pytest

from sobits_sim_worlds import geometry as g


def test_parse_pose_pads_and_truncates():
    assert g.parse_pose(None) == [0.0] * 6
    assert g.parse_pose(' 1 2 3 ') == [1.0, 2.0, 3.0, 0.0, 0.0, 0.0]
    assert g.parse_pose('1 2 3 4 5 6 7') == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


def test_rotation_conventions():
    q = g.quat_from_rpy(0.0, 0.0, math.pi / 2)  # yaw 90 deg
    assert q == pytest.approx((0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))
    assert g.rotate(q, (1.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)
    assert g.from_wxyz(g.to_wxyz(q)) == q
    r, p, y = 0.3, -0.2, 1.1  # fixed-axis XYZ: yaw * pitch * roll
    composed = g.qmul(g.quat_from_rpy(0, 0, y), g.qmul(g.quat_from_rpy(0, p, 0), g.quat_from_rpy(r, 0, 0)))
    assert composed == pytest.approx(g.quat_from_rpy(r, p, y))
