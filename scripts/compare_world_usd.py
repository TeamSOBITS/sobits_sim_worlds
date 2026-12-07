#!/usr/bin/env python3
"""Compare two world USDs by what Isaac Sim loads, ignoring prim paths and order (ADR 0006; migration check).

Needs a pxr python (usd-core or the IsaacLab venv). Compared as multisets, in world coordinates:
  colliders     geometry type and size (cube size, sphere / capsule / cylinder dims, mesh point and face counts),
                transform, collision approximation, bound physics material (friction, restitution)
  rigid bodies  transform, enabled / kinematic, mass, centre of mass, diagonal inertia
  visual meshes transform, point and face counts
  joints, lights, physics scenes   type, transform (lights), gravity (scenes)
Positions within --tol metres, rotations within 1e-4. Exit 1 on any difference.

  python3 scripts/compare_world_usd.py export/usd/rcw2026_arena.usda composed.usda
"""
import argparse
import collections
import sys

from pxr import Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade


def r(vals, step):
    return tuple(round(float(v) / step) * step + 0.0 for v in vals)


def xform(prim, cache, tol):
    m = cache.GetLocalToWorldTransform(prim)
    t = m.ExtractTranslation()
    rot = m.ExtractRotationMatrix()
    rows = [rot.GetRow(i) for i in range(3)]
    scale = tuple(r([sum(v * v for v in row) ** 0.5 for row in rows], 1e-4))
    return r(t, tol) + r([v for row in rows for v in row], 1e-4) + scale


def get(prim, name, default=None):
    a = prim.GetAttribute(name)
    v = a.Get() if a and a.HasAuthoredValue() else None
    return default if v is None else v


def geom_key(prim):
    t = prim.GetTypeName()
    if t == 'Cube':
        return (t, r([get(prim, 'size', 2.0)], 1e-6))
    if t == 'Sphere':
        return (t, r([get(prim, 'radius', 1.0)], 1e-6))
    if t in ('Cylinder', 'Capsule', 'Cone'):
        return (t, r([get(prim, 'radius', 1.0), get(prim, 'height', 2.0)], 1e-6), get(prim, 'axis', 'Z'))
    if t == 'Mesh':
        return (t, len(get(prim, 'points', [])), len(get(prim, 'faceVertexCounts', [])))
    if t == 'Plane':
        return (t, get(prim, 'axis', 'Z'), r([get(prim, 'width', 2.0), get(prim, 'length', 2.0)], 1e-6))
    return (t,)


def physics_material(prim):
    mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial('physics')
    if not mat:
        return ()
    p = mat.GetPrim()
    return r([get(p, n, 0.0) for n in ('physics:staticFriction', 'physics:dynamicFriction', 'physics:restitution')],
             1e-6)


def scan(path, tol):
    stage = Usd.Stage.Open(path)
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    out = collections.defaultdict(collections.Counter)
    for prim in stage.Traverse():
        if not prim.IsActive():
            continue
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            enabled = get(prim, 'physics:collisionEnabled', True)
            approx = get(prim, 'physics:approximation', '')
            out['colliders'][geom_key(prim) + (xform(prim, cache, tol), str(approx), bool(enabled),
                                               physics_material(prim))] += 1
        elif prim.IsA(UsdGeom.Mesh) and UsdGeom.Imageable(prim).ComputeVisibility() != 'invisible':
            out['visual meshes'][geom_key(prim) + (xform(prim, cache, tol),)] += 1
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            out['rigid bodies'][(xform(prim, cache, tol), bool(get(prim, 'physics:rigidBodyEnabled', True)),
                                 bool(get(prim, 'physics:kinematicEnabled', False)),
                                 r([get(prim, 'physics:mass', 0.0)], 1e-6),
                                 r(get(prim, 'physics:centerOfMass', (0, 0, 0)), 1e-6),
                                 r(get(prim, 'physics:diagonalInertia', (0, 0, 0)), 1e-6))] += 1
        if prim.IsA(UsdPhysics.Joint):
            out['joints'][(prim.GetTypeName(),)] += 1
        if prim.HasAPI(UsdLux.LightAPI) or 'Light' in prim.GetTypeName():
            intensity = r([get(prim, 'inputs:intensity', 0.0)], 1e-3)
            out['lights'][(prim.GetTypeName(), xform(prim, cache, tol), intensity)] += 1
        if prim.IsA(UsdPhysics.Scene):
            out['physics scenes'][(r(get(prim, 'physics:gravityDirection', (0, 0, -1)), 1e-6),
                                   r([get(prim, 'physics:gravityMagnitude', 9.81)], 1e-6))] += 1
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('first')
    ap.add_argument('second')
    ap.add_argument('--tol', type=float, default=1e-5, help='position tolerance in metres (default %(default)s)')
    ap.add_argument('--show', type=int, default=6)
    args = ap.parse_args(argv)
    a, b = scan(args.first, args.tol), scan(args.second, args.tol)
    ok = True
    for kind in sorted(set(a) | set(b)):
        only_a, only_b = a[kind] - b[kind], b[kind] - a[kind]
        print('%-15s %5d / %5d%s' % (kind, sum(a[kind].values()), sum(b[kind].values()),
                                     '' if not (only_a or only_b) else
                                     '   %d only in the first, %d only in the second'
                                     % (sum(only_a.values()), sum(only_b.values()))))
        for k in list(only_a)[:args.show]:
            print('    - %s' % (k,))
        for k in list(only_b)[:args.show]:
            print('    + %s' % (k,))
        ok &= not (only_a or only_b)
    print('same' if ok else 'DIFFERENT')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
