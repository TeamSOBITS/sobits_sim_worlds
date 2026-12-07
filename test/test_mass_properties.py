"""assets.mass_properties: mass properties from triangle meshes and the check of authored ones."""
import numpy as np
import pytest

from sobits_sim_worlds.assets import mass_properties as si

BOX = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
FACES = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (0, 4, 7, 3), (1, 2, 6, 5)]  # outward


def box_triangles(size=(0.2, 0.4, 0.6), centre=(0.1, 0, 0.5)):
    pts = (BOX - 0.5) * size + centre
    return np.array([pts[[f[0], f[k], f[k + 1]]] for f in FACES for k in (1, 2)])


def box_inertia(m, a, b, c):
    return np.diag([m * (b * b + c * c), m * (a * a + c * c), m * (a * a + b * b)]) / 12


def test_mesh_properties_of_a_box():
    props = si.mesh_properties(box_triangles(), 2.0)
    assert props.mass == 2.0
    np.testing.assert_allclose(props.com, [0.1, 0, 0.5], atol=1e-12)
    np.testing.assert_allclose(props.inertia, box_inertia(2.0, 0.2, 0.4, 0.6), atol=1e-12)
    flipped = si.mesh_properties(box_triangles()[:, [0, 2, 1]], 2.0)  # inward normals give the same body
    np.testing.assert_allclose(flipped.inertia, props.inertia, atol=1e-12)


def test_closed_and_convex_hull():
    tri = box_triangles()
    assert si.is_closed(tri)
    assert not si.is_closed(tri[1:])
    hull = si.convex_hull(tri[1:].reshape(-1, 3))
    np.testing.assert_allclose(si.mesh_properties(hull, 2.0).inertia, box_inertia(2.0, 0.2, 0.4, 0.6), atol=1e-12)


def test_principal_axes_round_trip():
    rot = si.matrix_from_quat([np.cos(0.3), 0.2, np.sin(0.3), 0.5])
    props = si.MassProperties(1.0, [0, 0, 0], rot @ np.diag([1.0, 2.0, 2.5]) @ rot.T)
    moments, quat = props.principal()
    np.testing.assert_allclose(moments, [1.0, 2.0, 2.5])
    back = si.matrix_from_quat(quat)
    np.testing.assert_allclose(back @ np.diag(moments) @ back.T, props.inertia, atol=1e-12)
    assert si.MassProperties.from_dict(props.as_dict()).inertia == pytest.approx(props.inertia, rel=1e-5)


def test_check_rejects_impossible_and_swapped_inertia():
    tri = box_triangles()
    comp = si.mesh_properties(tri, 1.0)
    points = tri.reshape(-1, 3)
    assert si.check(comp, comp, points) == []
    close = si.MassProperties(1.0, comp.com, comp.inertia * 1.3)  # a shell-like body: kept
    assert si.check(close, comp, points) == []
    huge = si.MassProperties(1.0, comp.com, comp.inertia * 20)
    problems = si.check(huge, comp, points)
    assert any('exceeds m r_max^2' in p for p in problems) and any('x the geometry' in p for p in problems)
    swapped = si.MassProperties(1.0, comp.com, np.diag(np.diag(comp.inertia)[[2, 1, 0]]))
    assert any('x the geometry' in p for p in si.check(swapped, comp, points))
    moved = si.MassProperties(1.0, comp.com + [0, 0, 0.1], comp.inertia)
    assert any('com' in p for p in si.check(moved, comp, points))
    bad = si.MassProperties(1.0, comp.com, np.diag([0.01, 0.01, 0.05]))
    assert any('triangle inequality' in p for p in si.check(bad, comp, points))
