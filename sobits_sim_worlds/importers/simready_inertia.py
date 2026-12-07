"""Mass properties of a SimReady rigid body (ADR 0004): the package's own (UsdPhysics MassAPI on its colliders) and
the ones of its collider meshes at the package mass with a uniform density, which is what PhysX computes when they
are not authored. Some packages author inertia their shape cannot have (dishware_mug_a01: about 20x, beyond m r^2);
check() finds those, and the importer then uses the computed values (or a pinned override from
config/simready_assets.yaml).

All values are in the rigid body frame: mass (kg), com (m), inertia (3x3 tensor about the com, kg m^2). The mesh
maths needs only numpy (scipy for convex hulls); reading a stage needs pxr (usd-core).
"""
import numpy as np

# Package inertia is kept when every body-axis moment is within this factor of the computed one
TOLERANCE = 1.5
# ... and its centre of mass within this fraction of the collider's largest extent
COM_TOLERANCE = 0.1


class MassProperties:
    def __init__(self, mass, com, inertia):
        self.mass = float(mass)
        self.com = np.asarray(com, float)
        self.inertia = np.asarray(inertia, float)

    def principal(self):
        """(principal moments ascending, quaternion w x y z of the principal axes in the body frame)."""
        w, v = np.linalg.eigh(self.inertia)
        if np.linalg.det(v) < 0:
            v[:, 2] = -v[:, 2]
        return w, quat_from_matrix(v)

    def as_dict(self):
        i = self.inertia
        return {'mass': round(self.mass, 6), 'com': [round(float(v), 6) for v in self.com],
                'inertia': [float('%.6g' % v) for v in (i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2])]}

    @classmethod
    def from_dict(cls, d):
        xx, yy, zz, xy, xz, yz = d['inertia']
        return cls(d['mass'], d['com'], [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])


def quat_from_matrix(r):
    """Quaternion [w, x, y, z] of a rotation matrix whose columns are the rotated axes."""
    t = np.trace(r)
    if t > 0:
        s = 2 * np.sqrt(1 + t)
        q = [s / 4, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + r[i, i] - r[j, j] - r[k, k])
        q = [0.0] * 4
        q[0] = (r[k, j] - r[j, k]) / s
        q[1 + i] = s / 4
        q[1 + j] = (r[j, i] + r[i, j]) / s
        q[1 + k] = (r[k, i] + r[i, k]) / s
    q = np.array(q) / np.linalg.norm(q)
    return (q if q[0] >= 0 else -q).tolist()


def matrix_from_quat(q):
    """Rotation matrix (columns = rotated axes) of a quaternion [w, x, y, z]."""
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _combine(parts):
    """Sum of MassProperties (parallel axis theorem)."""
    mass = sum(p.mass for p in parts)
    com = sum(p.mass * p.com for p in parts) / mass
    inertia = np.zeros((3, 3))
    for p in parts:
        d = p.com - com
        inertia += p.inertia + p.mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return MassProperties(mass, com, inertia)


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


def is_closed(tri, weld=1e-6):
    """True when every edge of the welded mesh is shared by exactly two triangles."""
    keys = np.round(tri.reshape(-1, 3) / weld).astype(np.int64)
    _, ids = np.unique(keys, axis=0, return_inverse=True)
    ids = ids.reshape(-1, 3)
    edges = np.sort(np.concatenate([ids[:, [0, 1]], ids[:, [1, 2]], ids[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    return bool((counts == 2).all())


def convex_hull(points):
    """Outward-facing triangles of the convex hull of points."""
    from scipy.spatial import ConvexHull
    hull = ConvexHull(points)
    tri = points[hull.simplices]
    centre = points[hull.vertices].mean(0)
    flip = np.einsum('ij,ij->i', np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), tri[:, 0] - centre) < 0
    tri[flip] = tri[flip][:, [0, 2, 1]]
    return tri


def mesh_properties(tri, mass):
    """Mass properties of a closed triangle mesh at the given mass, uniform density (Eberly's polyhedral mass
    properties). None when the mesh encloses no volume."""
    p0, p1, p2 = tri[:, 0], tri[:, 1], tri[:, 2]
    d = np.cross(p1 - p0, p2 - p0)
    t0 = p0 + p1
    f1 = t0 + p2
    t1 = p0 * p0
    t2 = t1 + p1 * t0
    f2 = t2 + p2 * f1
    f3 = p0 * t1 + p1 * t2 + p2 * f2
    g0, g1, g2 = f2 + p0 * (f1 + p0), f2 + p1 * (f1 + p1), f2 + p2 * (f1 + p2)
    vol = (d[:, 0] * f1[:, 0]).sum() / 6
    if abs(vol) < 1e-12:
        return None
    first = (d * f2).sum(0) / 24
    second = (d * f3).sum(0) / 60
    x, y, z = 0, 1, 2
    xy = (d[:, x] * (p0[:, y] * g0[:, x] + p1[:, y] * g1[:, x] + p2[:, y] * g2[:, x])).sum() / 120
    yz = (d[:, y] * (p0[:, z] * g0[:, y] + p1[:, z] * g1[:, y] + p2[:, z] * g2[:, y])).sum() / 120
    zx = (d[:, z] * (p0[:, x] * g0[:, z] + p1[:, x] * g1[:, z] + p2[:, x] * g2[:, z])).sum() / 120
    if vol < 0:  # inward normals
        vol, first, second, xy, yz, zx = -vol, -first, -second, -xy, -yz, -zx
    com = first / vol
    sxx, syy, szz = second
    inertia = np.array([[syy + szz, -xy, -zx], [-xy, szz + sxx, -yz], [-zx, -yz, sxx + syy]])
    inertia -= vol * (np.dot(com, com) * np.eye(3) - np.outer(com, com))
    return MassProperties(mass, com, inertia * mass / vol)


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
    vols = [_volume(tri) for _, tri, _ in meshes]
    masses = [_mass_api(prim)[1] for prim, _, _ in meshes]
    body_mass = _mass_api(body)[1]
    if all(masses):
        parts = [MassProperties(m, p.com, p.inertia * m) for m, (_, _, p) in zip(masses, meshes)]
    else:
        total = body_mass or sum(m for m in masses if m) or 1.0
        parts = [MassProperties(total * v / sum(vols), p.com, p.inertia * total * v / sum(vols))
                 for v, (_, _, p) in zip(vols, meshes)]
    props = _combine(parts)
    if body_mass:
        props = MassProperties(body_mass, props.com, props.inertia * body_mass / props.mass)
    props.method = 'mesh + convex hull' if hulls else 'mesh'
    return props


def _volume(tri):
    p0, p1, p2 = tri[:, 0], tri[:, 1], tri[:, 2]
    return abs(np.einsum('ij,ij->i', p0, np.cross(p1, p2)).sum() / 6)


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
    props = _combine(parts) if parts else None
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


def check(pkg, comp, points=None):
    """Reasons the package's mass properties cannot be right or are off from the collider's ([] when they pass).
    points: the collider vertices in the body frame (for the m r_max^2 bound and the extent)."""
    reasons = []
    if pkg is None or comp is None:
        return reasons
    w = np.linalg.eigvalsh(pkg.inertia)
    if w[0] + w[1] < w[2] * (1 - 1e-3):
        reasons.append('principal moments %s break the triangle inequality' % ', '.join('%.3g' % v for v in w))
    pts = points
    if pts is not None:
        rel = pts - pkg.com
        for ax, name in enumerate('xyz'):
            other = [k for k in range(3) if k != ax]
            bound = pkg.mass * (rel[:, other] ** 2).sum(1).max()
            if pkg.inertia[ax, ax] > bound * (1 + 1e-3):
                reasons.append('I%s%s %.3g exceeds m r_max^2 = %.3g' % (name, name, pkg.inertia[ax, ax], bound))
        extent = (pts.max(0) - pts.min(0)).max()
        off = np.linalg.norm(pkg.com - comp.com)
        if off > COM_TOLERANCE * extent:
            reasons.append('com %.3f m from the geometric one (%.0f%% of the extent)' % (off, 100 * off / extent))
    ratio = np.diag(pkg.inertia) / np.diag(comp.inertia)
    if (ratio > TOLERANCE).any() or (ratio < 1 / TOLERANCE).any():
        reasons.append('Ixx Iyy Izz %s x the collider\'s' % ' '.join('%.2g' % r for r in ratio))
    return reasons
