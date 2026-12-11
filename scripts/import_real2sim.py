#!/usr/bin/env python3
"""real2sim:// models on demand (importers/real2sim.py, importers/real2sim_build.py): real2sim's cup, plate and room
built into <asset root>/real2sim/<name>/ (Gazebo model.sdf, Isaac <name>.usda, MuJoCo <name>.xml). SceneClient and
the world composers run this themselves on first use ($SOBITS_REAL2SIM_PYTHON selects the interpreter: numpy, scipy,
trimesh, fast_simplification, Pillow, mujoco, e.g. ~/venvs/simready).

  python3 scripts/import_real2sim.py cup plate room      # build (or rebuild) them now
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.importers import real2sim  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='+', help='%s, or real2sim:// uris' % ', '.join(real2sim.MODELS))
    ap.add_argument('--root', help='cache root (default: $SOBITS_REAL2SIM_ROOT or <asset root>/real2sim)')
    args = ap.parse_args(argv)
    from sobits_sim_worlds.importers import real2sim_build as rb
    failed = 0
    for item in args.models:
        name = real2sim.parse_uri(item if real2sim.is_real2sim(item) else real2sim.SCHEME + item)
        data = rb.build(name, args.root)
        failed += any(not str(s).startswith('ok') for s in data['status'].values())
    return 1 if failed == len(args.models) else 0


if __name__ == '__main__':
    sys.exit(main())
