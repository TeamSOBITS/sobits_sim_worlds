#!/usr/bin/env python3
"""Import a model listed by ToxSam/open-source-3D-assets into models/ (ADR 0005, importers/toxsam.py).

Checks the collection's licence, scales the GLB to the real size given (refusing sizes atypical for its type),
splits its collision into convex parts with CoACD, computes the inertia from them and adds a config/model_assets.yaml
entry with confirmed: false. Export the model with export_sim_formats.py --models <name> afterwards.
Needs numpy, scipy, trimesh and coacd (e.g. ~/venvs/simready).

  python3 scripts/import_toxsam.py --list avatar-show
  python3 scripts/import_toxsam.py avatar-show CoffeeMug --name toxsam_coffee_mug --height 0.095 --mass 0.3
  python3 scripts/import_toxsam.py avatar-show Table_Round_01 --name toxsam_round_table --height 0.75 --static
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.importers import toxsam  # noqa: E402


def list_assets(project_id):
    projects = toxsam.projects()
    if not project_id:
        for p in projects.values():
            print('%-34s %-8s %s' % (p['id'], p.get('license'), p['name']))
        return 0
    project = projects.get(project_id) or projects.get('pm-' + project_id)
    if project is None:
        sys.exit('error: no ToxSam collection %s' % project_id)
    print('%s (%s, licence %s)' % (project['name'], project['id'], project.get('license')))
    for a in toxsam.assets(project):
        at = toxsam.attributes(a)
        size = (a.get('metadata') or {}).get('file_size', 0) / 1e6
        print('  %-32s %-12s %-14s %6.1f MB' % (a['name'], at.get('Category', ''), at.get('Type', ''), size))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('collection', nargs='?', help='ToxSam collection id (pm-avatar-show or avatar-show)')
    ap.add_argument('asset', nargs='?', help='asset name or id in the collection (CoffeeMug, avatar-show-006)')
    ap.add_argument('--list', action='store_true', help='list the collections, or the assets of one')
    ap.add_argument('--name', help='model name in models/ (lower case, e.g. toxsam_coffee_mug)')
    size = ap.add_mutually_exclusive_group()  # one is required for an import (the GLBs have game scale)
    size.add_argument('--height', type=float, help='scale to this height (m)')
    size.add_argument('--length', type=float, help='scale so the largest extent is this long (m)')
    size.add_argument('--scale', type=float, help='scale factor of the GLB')
    ap.add_argument('--mass', type=float, help='mass (kg) of a dynamic model')
    ap.add_argument('--static', action='store_true', help='static model (no inertial)')
    ap.add_argument('--coacd-threshold', type=float, default=toxsam.COACD_THRESHOLD)
    ap.add_argument('--max-hulls', type=int, default=toxsam.MAX_HULLS)
    ap.add_argument('--force', action='store_true', help='import although the size check fails')
    args = ap.parse_args(argv)
    if args.list:
        return list_assets(args.collection)
    if not (args.collection and args.asset and args.name):
        ap.error('collection, asset and --name are required (or --list)')
    toxsam.import_asset(args.collection, args.asset, args.name, mass=args.mass, static=args.static,
                        height=args.height, length=args.length, scale=args.scale, threshold=args.coacd_threshold,
                        max_hulls=args.max_hulls, force=args.force)
    return 0


if __name__ == '__main__':
    sys.exit(main())
