#!/usr/bin/env python3
"""Compare two world MJCFs by what MuJoCo simulates, ignoring names and order (ADR 0006; migration check).

Both files are compiled (plugins and <extension> stripped) and put through mj_forward at qpos0. Compared as
multisets: every geom (type, size, world position and rotation, contype / conaffinity / group, friction, solref /
solimp, condim, margin / gap, mesh vertex and hull counts, material rgba) and every body (mass, world inertial
position, joints). Positions within --tol metres, everything else within 1e-6. Exit 1 on any difference.

  python3 scripts/compare_world_mjcf.py export/mjcf/rcw2026_arena/rcw2026_arena.xml composed.xml
"""
import argparse
import collections
import re
import sys
from pathlib import Path

import mujoco
import numpy as np


def load(path):
    text = Path(path).read_text()
    text = re.sub(r'<extension>.*?</extension>', '', text, flags=re.S)
    text = re.sub(r'<plugin [^>]*/>', '', text)
    tmp = Path(path).with_name('_compare_%s' % Path(path).name)
    tmp.write_text(text)
    try:
        m = mujoco.MjModel.from_xml_path(str(tmp))
    finally:
        tmp.unlink()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return m, d


def r(vals, step):
    return tuple(round(float(v) / step) * step + 0.0 for v in np.ravel(vals))


def geoms(m, d, tol):
    out = []
    for g in range(m.ngeom):
        mesh = m.geom_dataid[g] if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else -1
        mesh_info = (int(m.mesh_vertnum[mesh]), int(m.mesh_graph[m.mesh_graphadr[mesh]])
                     if m.mesh_graphadr[mesh] >= 0 else -1) if mesh >= 0 else ()
        mat = m.geom_matid[g]
        out.append((int(m.geom_type[g]), r(m.geom_size[g], 1e-6), r(d.geom_xpos[g], tol), r(d.geom_xmat[g], 1e-4),
                    int(m.geom_contype[g]), int(m.geom_conaffinity[g]), int(m.geom_group[g]), int(m.geom_condim[g]),
                    r(m.geom_friction[g], 1e-6), r(m.geom_solref[g], 1e-6), r(m.geom_solimp[g], 1e-6),
                    r([m.geom_margin[g], m.geom_gap[g]], 1e-6), mesh_info,
                    r(m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g], 1e-4)))
    return collections.Counter(out)


def bodies(m, d, tol):
    out = []
    for b in range(1, m.nbody):
        first = m.body_jntadr[b]
        joints = tuple(sorted(int(m.jnt_type[j]) for j in range(first, first + m.body_jntnum[b])))
        out.append((r([m.body_mass[b]], 1e-6), r(d.xipos[b], tol), joints))
    return collections.Counter(out)


def diff(name, a, b, show):
    only_a, only_b = a - b, b - a
    if only_a or only_b:
        print('%s: %d only in the first, %d only in the second' % (name, sum(only_a.values()), sum(only_b.values())))
        for k in list(only_a)[:show]:
            print('  - %s' % (k,))
        for k in list(only_b)[:show]:
            print('  + %s' % (k,))
    return not (only_a or only_b)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('first')
    ap.add_argument('second')
    ap.add_argument('--tol', type=float, default=1e-5, help='position tolerance in metres (default %(default)s)')
    ap.add_argument('--show', type=int, default=8, help='differences listed per kind')
    args = ap.parse_args(argv)
    (m1, d1), (m2, d2) = load(args.first), load(args.second)
    print('first: %d bodies, %d geoms, %d meshes; second: %d bodies, %d geoms, %d meshes'
          % (m1.nbody, m1.ngeom, m1.nmesh, m2.nbody, m2.ngeom, m2.nmesh))
    ok = diff('geoms', geoms(m1, d1, args.tol), geoms(m2, d2, args.tol), args.show)
    ok &= diff('bodies', bodies(m1, d1, args.tol), bodies(m2, d2, args.tol), args.show)
    ok &= m1.nq == m2.nq and m1.nv == m2.nv
    print('same' if ok else 'DIFFERENT (nq %d/%d, nv %d/%d)' % (m1.nq, m2.nq, m1.nv, m2.nv))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
