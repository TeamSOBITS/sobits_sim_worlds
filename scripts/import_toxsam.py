#!/usr/bin/env python3
"""ToxSam models on demand (ADR 0005, importers/toxsam.py, importers/toxsam_build.py).

A scene or SceneClient.spawn uses toxsam://<name>; <name> is an entry of config/toxsam_assets.yaml (the ToxSam
collection and asset, the real size, the mass, the attribution). On first use the model is built from the pinned
ToxSam GLB into <asset root>/toxsam/<name>/ (Gazebo model.sdf, Isaac <name>.usda, MuJoCo <name>.xml) and never
uploaded to our Hugging Face datasets. SceneClient and the MuJoCo world composer run this script themselves when the
files are missing or the recipe changed ($SOBITS_TOXSAM_PYTHON selects the interpreter). Needs numpy, scipy, trimesh, PyYAML,
coacd and mujoco (e.g. ~/venvs/simready), and $SDF2USD_BIN, $USD_PATH, $SDF2MJCF_BIN for the converters.

  python3 scripts/import_toxsam.py --list                       # the collections
  python3 scripts/import_toxsam.py --list avatar-show           # the assets of one
  python3 scripts/import_toxsam.py --add avatar-show CoffeeMug --name toxsam_coffee_mug --height 0.095 --mass 0.3
  python3 scripts/import_toxsam.py toxsam_coffee_mug            # build (or rebuild) it now
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.importers import toxsam  # noqa: E402


def list_assets(project_id):
    from sobits_sim_worlds.importers import toxsam_build as tb
    projects = tb.projects()
    if not project_id:
        for p in projects.values():
            print('%-34s %-8s %s' % (p['id'], p.get('license'), p['name']))
        return 0
    project = projects.get(project_id) or projects.get('pm-' + project_id)
    if project is None:
        sys.exit('error: no ToxSam collection %s' % project_id)
    print('%s (%s, licence %s)' % (project['name'], project['id'], project.get('license')))
    for a in tb.assets(project):
        at = tb.attributes(a)
        size = (a.get('metadata') or {}).get('file_size', 0) / 1e6
        print('  %-32s %-12s %-14s %6.1f MB' % (a['name'], at.get('Category', ''), at.get('Type', ''), size))
    return 0


def add(args, manifest):
    from sobits_sim_worlds.importers import toxsam_build as tb
    if not args.name:
        sys.exit('error: --add needs --name (lower case, e.g. toxsam_coffee_mug)')
    if args.name in toxsam.entries(manifest):
        sys.exit('error: %s is in %s already' % (args.name, manifest.name))
    text, report = tb.new_entry(args.add[0], args.add[1], args.name, args.height, args.length, args.scale,
                                args.mass, args.static, args.force)
    with open(manifest, 'a') as f:
        f.write(text)
    print(report)
    print('added %s to %s (confirmed: false until reviewed); build it with  %s %s'
          % (args.name, manifest.name, Path(__file__).name, args.name))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='*', help='names in config/toxsam_assets.yaml or toxsam:// uris to build')
    ap.add_argument('--root', help='cache root (default: $SOBITS_TOXSAM_ROOT or <asset root>/toxsam)')
    ap.add_argument('--manifest', type=Path, default=toxsam.MANIFEST, help='recipes (config/toxsam_assets.yaml)')
    ap.add_argument('--list', nargs='?', const='', metavar='COLLECTION',
                    help='list the collections, or the assets of one')
    ap.add_argument('--add', nargs=2, metavar=('COLLECTION', 'ASSET'),
                    help='add a recipe for ASSET of COLLECTION (pm-avatar-show or avatar-show) as --name')
    ap.add_argument('--name', help='model name for --add')
    size = ap.add_mutually_exclusive_group()  # one is required for --add (the GLBs have game scale)
    size.add_argument('--height', type=float, help='real height (m)')
    size.add_argument('--length', type=float, help='real largest extent (m)')
    size.add_argument('--scale', type=float, help='scale factor of the GLB')
    ap.add_argument('--mass', type=float, help='mass (kg) of a dynamic model')
    ap.add_argument('--static', action='store_true', help='static model (no inertial)')
    ap.add_argument('--force', action='store_true', help='add although the size check fails')
    args = ap.parse_args(argv)
    if args.list is not None:
        return list_assets(args.list)
    if args.add:
        return add(args, args.manifest)
    if not args.models:
        ap.error('name a model to build, or use --list / --add')
    from sobits_sim_worlds.importers import toxsam_build as tb  # needs numpy, trimesh: after --help works anywhere
    failed = 0
    for item in args.models:
        name = toxsam.parse_uri(item if toxsam.is_toxsam(item) else toxsam.SCHEME + item)
        data = tb.build(name, args.root, args.manifest)
        failed += any(not str(s).startswith('ok') for s in data['status'].values())
    return 1 if failed == len(args.models) else 0


if __name__ == '__main__':
    sys.exit(main())
