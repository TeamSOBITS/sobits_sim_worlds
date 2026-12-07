"""importers.simready_inertia (SimReady mass properties from USD) and the pinned inertia field of the registry."""
import numpy as np
import pytest

from sobits_sim_worlds.assets import registry
from sobits_sim_worlds.assets.mass_properties import check
from test_mass_properties import BOX, FACES, box_inertia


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
    from sobits_sim_worlds.importers import simready_inertia as si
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
    assert check(pkg, comp, si.collider_points(body))
