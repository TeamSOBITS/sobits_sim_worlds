"""Mass properties of a rigid body from its geometry, and a check of authored ones against them.

Used for NVIDIA SimReady packages (importers.simready_inertia) and the Gazebo models in models/
(assets.model_inertia). Values are in the body (link) frame: mass (kg), com (m), inertia (3x3 tensor about the
com, kg m^2). Needs numpy; scipy for convex hulls.
"""
import numpy as np

# Authored inertia passes when every body-axis moment is within this factor of the computed one
TOLERANCE = 1.5
# ... and the authored centre of mass lies within this fraction of the collider's largest extent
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


def combine(parts):
    """Sum of MassProperties (parallel axis theorem)."""
    mass = sum(p.mass for p in parts)
    com = sum(p.mass * p.com for p in parts) / mass
    inertia = np.zeros((3, 3))
    for p in parts:
        d = p.com - com
        inertia += p.inertia + p.mass * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return MassProperties(mass, com, inertia)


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


def volume(tri):
    p0, p1, p2 = tri[:, 0], tri[:, 1], tri[:, 2]
    return abs(np.einsum('ij,ij->i', p0, np.cross(p1, p2)).sum() / 6)


def impossible(props, points=None):
    """Reasons no rigid body can have these mass properties ([] when none): not positive definite, principal
    moments breaking the triangle inequality, or a moment above m r_max^2 about an axis through the com (points:
    the body's vertices in its frame)."""
    reasons = []
    w = np.linalg.eigvalsh(props.inertia)
    if w[0] <= 0:
        return ['inertia not positive definite (principal moments %s)' % ', '.join('%.3g' % v for v in w)]
    if w[0] + w[1] < w[2] * (1 - 1e-3):
        reasons.append('principal moments %s break the triangle inequality' % ', '.join('%.3g' % v for v in w))
    if points is not None:
        rel = points - props.com
        for ax, name in enumerate('xyz'):
            other = [k for k in range(3) if k != ax]
            bound = props.mass * (rel[:, other] ** 2).sum(1).max()
            if props.inertia[ax, ax] > bound * (1 + 1e-3):
                reasons.append('I%s%s %.3g exceeds m r_max^2 = %.3g' % (name, name, props.inertia[ax, ax], bound))
    return reasons


def deviations(pkg, comp, points=None):
    """Ways the authored mass properties (pkg) are off from the geometric ones (comp) ([] when within TOLERANCE
    per body axis and a com within COM_TOLERANCE of the extent)."""
    reasons = []
    if points is not None:
        extent = (points.max(0) - points.min(0)).max()
        off = np.linalg.norm(pkg.com - comp.com)
        if off > COM_TOLERANCE * extent:
            reasons.append('com %.3f m from the geometric one (%.0f%% of the extent)' % (off, 100 * off / extent))
    ratio = np.diag(pkg.inertia) / np.diag(comp.inertia)
    if (ratio > TOLERANCE).any() or (ratio < 1 / TOLERANCE).any():
        reasons.append('Ixx Iyy Izz %s x the geometry\'s' % ' '.join('%.2g' % r for r in ratio))
    return reasons


def check(pkg, comp, points=None):
    """Reasons the authored mass properties (pkg) cannot be right or are off from the geometric ones (comp); []
    when they pass. points: the geometry's vertices in the body frame (for the m r_max^2 bound and the extent)."""
    if pkg is None or comp is None:
        return []
    return impossible(pkg, points) + deviations(pkg, comp, points)


def from_parts(parts, mass):
    """Mass properties of solids given as triangle arrays (body frame) at a total mass, uniform density; an open
    mesh counts as its convex hull. (props or None, number of convex hulls used)."""
    props, vols, hulls = [], [], 0
    for tri in parts:
        if not is_closed(tri):
            tri = convex_hull(tri.reshape(-1, 3))
            hulls += 1
        p = mesh_properties(tri, 1.0)
        if p is not None:
            props.append(p)
            vols.append(volume(tri))
    if not props:
        return None, hulls
    total = sum(vols)
    return combine([MassProperties(mass * v / total, p.com, p.inertia * mass * v / total)
                    for v, p in zip(vols, props)]), hulls
