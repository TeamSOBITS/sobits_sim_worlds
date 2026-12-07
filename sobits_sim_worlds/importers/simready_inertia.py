"""Mass properties of a SimReady rigid body (ADR 0004): the package's own (UsdPhysics MassAPI on its colliders) and
the ones of its collider meshes at the package mass with a uniform density, which is what PhysX computes when they
are not authored. Some packages author inertia their shape cannot have (dishware_mug_a01: about 20x, beyond m r^2);
assets.mass_properties.check() finds those, and the importer then uses the computed values (or a pinned override
from config/simready_assets.yaml).

All values are in the rigid body frame: mass (kg), com (m), inertia (3x3 tensor about the com, kg m^2). The mesh
maths needs only numpy (scipy for convex hulls); reading a stage needs pxr (usd-core).
"""
import numpy as np

from sobits_sim_worlds.assets.mass_properties import (MassProperties, combine, convex_hull, is_closed,
                                                      matrix_from_quat, mesh_properties, volume)


def colliders(body):
    """Collider prims of a rigid body (instance proxies included, nested bodies pruned)."""
    from pxr import Usd, UsdPhysics
    out = []
    it = iter(Usd.PrimRange(body, Usd.TraverseInstanceProxies()))
    for prim in it:
        if prim != body and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            it.PruneChildren()
        elif prim.HasAPI(UsdPhysics.CollisionAPI):
            out.append(prim)
    return out


def _to_body(prim, body, cache):
    return np.array(cache.ComputeRelativeTransform(prim, body)[0])  # row-vector convention: p_body = p @ M


def triangles(prim, body, cache):
    """(n, 3, 3) triangles of a Mesh collider in the body frame, or None for other gprims."""
    from pxr import UsdGeom
    mesh = UsdGeom.Mesh(prim)
    if not mesh:
        return None
    pts = np.array(mesh.GetPointsAttr().Get() or [], float)
    counts = mesh.GetFaceVertexCountsAttr().Get() or []
    idx = np.array(mesh.GetFaceVertexIndicesAttr().Get() or [], int)
    if not len(pts) or not len(counts):
        return None
    m = _to_body(prim, body, cache)
    pts = pts @ m[:3, :3] + m[3, :3]
    tris, start = [], 0
    for n in counts:
        f = idx[start:start + n]
        tris += [(f[0], f[k], f[k + 1]) for k in range(1, n - 1)]
        start += n
    if (mesh.GetOrientationAttr().Get() or UsdGeom.Tokens.rightHanded) == UsdGeom.Tokens.leftHanded:
        tris = [(a, c, b) for a, b, c in tris]
    tri = pts[np.array(tris)]
    if np.linalg.det(m[:3, :3]) < 0:
        tri = tri[:, [0, 2, 1]]
    return tri


def _mass_api(prim):
    from pxr import UsdPhysics
    api = UsdPhysics.MassAPI(prim)
    mass = api.GetMassAttr().Get() if prim.HasAPI(UsdPhysics.MassAPI) else None
    return api, (float(mass) if mass and mass > 0 else None)


def computed(body):
    """Mass properties of the body's collider meshes at the package mass (uniform density over all colliders when
    only the body or no collider has a mass); a mesh that is not closed counts as its convex hull. None when a
    collider is not a mesh or encloses no volume. .method says which: 'mesh' or 'mesh + convex hull'."""
    from pxr import UsdGeom
    cache = UsdGeom.XformCache()
    meshes = []
    hulls = 0
    for prim in colliders(body):
        tri = triangles(prim, body, cache)
        if tri is None:
            return None
        if not is_closed(tri):
            tri = convex_hull(tri.reshape(-1, 3))
            hulls += 1
        part = mesh_properties(tri, 1.0)
        if part is None:
            return None
        meshes.append((prim, tri, part))
    if not meshes:
        return None
    vols = [volume(tri) for _, tri, _ in meshes]
    masses = [_mass_api(prim)[1] for prim, _, _ in meshes]
    body_mass = _mass_api(body)[1]
    if all(masses):
        parts = [MassProperties(m, p.com, p.inertia * m) for m, (_, _, p) in zip(masses, meshes)]
    else:
        total = body_mass or sum(m for m in masses if m) or 1.0
        parts = [MassProperties(total * v / sum(vols), p.com, p.inertia * total * v / sum(vols))
                 for v, (_, _, p) in zip(vols, meshes)]
    props = combine(parts)
    if body_mass:
        props = MassProperties(body_mass, props.com, props.inertia * body_mass / props.mass)
    props.method = 'mesh + convex hull' if hulls else 'mesh'
    return props


def _principal_axes(api):
    """Columns = principal axes of a MassAPI (identity when principalAxes is unauthored or zero)."""
    q = api.GetPrincipalAxesAttr().Get()
    if q is None or not (q.GetReal() or any(q.GetImaginary())):
        return np.eye(3)
    return matrix_from_quat([q.GetReal()] + list(q.GetImaginary()))


def package(body, fallback=None):
    """Mass properties as the package authors them: each collider's MassAPI mass, centerOfMass, diagonalInertia and
    principalAxes (a value left unauthored comes from fallback's collider geometry), body-level values override.
    None when no mass is authored."""
    from pxr import UsdGeom, UsdPhysics
    cache = UsdGeom.XformCache()
    parts = []
    for prim in colliders(body):
        api, mass = _mass_api(prim)
        if not mass:
            continue
        m = _to_body(prim, body, cache)
        rot = m[:3, :3] / np.linalg.norm(m[:3, :3], axis=1)[:, None]
        tri = triangles(prim, body, cache)
        geom = mesh_properties(tri, mass) if tri is not None else None
        com = api.GetCenterOfMassAttr().Get()
        if com is not None and all(np.isfinite(com)):
            com = np.array(com) @ m[:3, :3] + m[3, :3]
        else:
            com = geom.com if geom else m[3, :3]
        diag = api.GetDiagonalInertiaAttr().Get()
        if diag is not None and any(v > 0 for v in diag):
            axes = _principal_axes(api)
            local = axes @ np.diag(diag) @ axes.T
            inertia = rot.T @ local @ rot
        elif geom:
            inertia = geom.inertia
        else:
            return None
        parts.append(MassProperties(mass, com, inertia))
    props = combine(parts) if parts else None
    api, body_mass = _mass_api(body)
    if body_mass:
        base = props or fallback
        props = base and MassProperties(body_mass, base.com, base.inertia * body_mass / base.mass)
    if props and body.HasAPI(UsdPhysics.MassAPI):
        com = api.GetCenterOfMassAttr().Get()
        if com is not None and all(np.isfinite(com)):
            props.com = np.array(com)
        diag = api.GetDiagonalInertiaAttr().Get()
        if diag is not None and any(v > 0 for v in diag):
            axes = _principal_axes(api)
            props.inertia = axes @ np.diag(diag) @ axes.T
    return props


def collider_points(body):
    """All collider vertices of the body in its frame (None when a collider is not a mesh)."""
    from pxr import UsdGeom
    cache = UsdGeom.XformCache()
    pts = [triangles(p, body, cache) for p in colliders(body)]
    pts = [t.reshape(-1, 3) for t in pts if t is not None]
    return np.concatenate(pts) if pts else None
