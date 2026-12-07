"""importers.simready_inertia: mass properties of SimReady rigid bodies and the check of the package's."""
import numpy as np
import pytest

from sobits_sim_worlds.assets import registry
from sobits_sim_worlds.importers import simready_inertia as si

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
    assert any('exceeds m r_max^2' in p for p in problems) and any('x the collider' in p for p in problems)
    swapped = si.MassProperties(1.0, comp.com, np.diag(np.diag(comp.inertia)[[2, 1, 0]]))
    assert any('x the collider' in p for p in si.check(swapped, comp, points))
    moved = si.MassProperties(1.0, comp.com + [0, 0, 0.1], comp.inertia)
    assert any('com' in p for p in si.check(moved, comp, points))
    bad = si.MassProperties(1.0, comp.com, np.diag([0.01, 0.01, 0.05]))
    assert any('triangle inequality' in p for p in si.check(bad, comp, points))


def test_registry_inertia_field():
    good = {'com': [0, 0, 0.03], 'inertia': [2.6e-3, 2.6e-3, 4.4e-3, 0, 0, 0]}
    assert registry.inertia_problems(good) == []
    assert registry.inertia_problems({'com': [0, 0], 'inertia': [1, 1, 1, 0, 0, 0]}) == ['com must be [x, y, z]']
    assert registry.inertia_problems(dict(good, inertia=[1, 1, 3, 0, 0, 0])) == [
        'principal moments break the triangle inequality']
    assert registry.inertia_problems(dict(good, inertia=[1, 1, 1, 2, 0, 0])) == ['inertia is not positive definite']
    entries = registry.load(registry.SIMREADY_MANIFEST)
    assert registry.simready_problems(entries, {}) == []
    assert {a for a, e in entries.items() if 'inertia' in e} == {
        'dishware_mug_a01', 'dishware_bowl_a01', 'food_bottle_mustard_a01'}


def test_package_and_collider_from_usd():
    """A SimReady-like body: an instanced collider authoring 20x its inertia under a body with no MassAPI."""
    pytest.importorskip('pxr')
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    proto = stage.DefinePrim('/Proto', 'Xform')
    mesh = UsdGeom.Mesh.Define(stage, '/Proto/mesh')
    pts = (BOX - 0.5) * (0.2, 0.4, 0.6)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in pts])
    mesh.CreateFaceVertexCountsAttr([4] * 6)
    mesh.CreateFaceVertexIndicesAttr([i for f in FACES for i in f])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    api = UsdPhysics.MassAPI.Apply(mesh.GetPrim())
    api.CreateMassAttr(2.0)
    api.CreateDiagonalInertiaAttr(Gf.Vec3f(*(20 * np.diag(box_inertia(2.0, 0.2, 0.4, 0.6)))))
    api.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
    api.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
    body = UsdGeom.Xform.Define(stage, '/asset/body')
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    inst = UsdGeom.Xform.Define(stage, '/asset/body/collider')
    inst.AddTranslateOp().Set(Gf.Vec3d(0.1, 0, 0.5))
    inst.GetPrim().GetReferences().AddInternalReference(proto.GetPath())
    inst.GetPrim().SetInstanceable(True)
    body = body.GetPrim()
    comp = si.computed(body)
    assert comp.method == 'mesh'
    np.testing.assert_allclose(comp.com, [0.1, 0, 0.5], atol=1e-6)
    np.testing.assert_allclose(comp.inertia, box_inertia(2.0, 0.2, 0.4, 0.6), rtol=1e-5, atol=1e-9)
    pkg = si.package(body, comp)
    np.testing.assert_allclose(pkg.inertia, 20 * comp.inertia, rtol=1e-5, atol=1e-9)
    np.testing.assert_allclose(pkg.com, [0.1, 0, 0.5], atol=1e-6)
    assert si.check(pkg, comp, si.collider_points(body))
