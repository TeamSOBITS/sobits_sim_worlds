#!/usr/bin/env python3
"""Fetch NVIDIA SimReady assets on demand and build their Isaac / MuJoCo / Gazebo files (ADR 0004).

Runs in a Python with usd-core, numpy, trimesh, coacd, mujoco and huggingface_hub (not the Isaac Sim venv: usd-core
shadows Isaac's pxr), e.g.

  python3 -m venv ~/venvs/simready && ~/venvs/simready/bin/pip install usd-core trimesh coacd mujoco huggingface_hub
  ~/venvs/simready/bin/python scripts/import_simready.py dishware_mug_a01 kitchenware_tray_a01
  ~/venvs/simready/bin/python scripts/import_simready.py food_can_tomatoSoup_a01 --formats isaac mujoco

SceneClient and mujoco.scene run it themselves for a simready://<asset> uri whose files are missing
(SOBITS_SIMREADY_PYTHON selects the interpreter). Results: <asset root>/simready/<asset>/simready.json.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.importers import simready  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('assets', nargs='+', help='asset names (dishware_mug_a01) or simready:// uris')
    ap.add_argument('--revision', default=simready.REVISION, help='dataset revision (default: the pinned one)')
    ap.add_argument('--root', help='cache root (default: $SOBITS_SIMREADY_ROOT or <asset root>/simready)')
    ap.add_argument('--formats', nargs='+', choices=simready.SIMS, default=list(simready.SIMS))
    ap.add_argument('--collision', choices=('auto', 'hull', 'coacd'), default='auto',
                    help='MuJoCo / Gazebo colliders (auto: CoACD for concave meshes)')
    ap.add_argument('--converter', choices=('builtin', 'usd2sdf'), default='builtin',
                    help='MuJoCo / Gazebo files: builtin writers, or gz-usd usd2sdf then gz-mujoco sdf2mjcf '
                    '($USD2SDF_BIN, $SDF2MJCF_BIN, $USD_PATH)')
    args = ap.parse_args(argv)
    from sobits_sim_worlds.importers import simready_build  # needs pxr: imported after --help works anywhere
    failed = 0
    for name in args.assets:
        asset, revision = simready.parse_uri(name if simready.is_simready(name) else simready.SCHEME + name)
        if not simready.is_simready(name):
            revision = args.revision
        data = simready_build.build(asset, revision, args.root, args.formats, args.collision,
                                    converter=args.converter)
        failed += any(not str(data['status'].get(s, '')).startswith('ok') for s in args.formats)
    return 1 if failed == len(args.assets) else 0


if __name__ == '__main__':
    sys.exit(main())
