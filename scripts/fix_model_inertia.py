#!/usr/bin/env python3
"""Compute the <inertial> (centre of mass and inertia) of Gazebo models in models/ from their collision geometry at
the link's mass, or make a model static (assets.model_inertia). Edits model.sdf in place, keeping its formatting;
the originals are copied to --backup first. Only links check_model_assets.py reports (error or warning) change,
unless --all-links.

  python3 scripts/fix_model_inertia.py trash_box laundry_basket --backup ~/backups/sobits_sim_worlds/inertia
  python3 scripts/fix_model_inertia.py chair_gray --mass link=1.0 --backup ...
  python3 scripts/fix_model_inertia.py owada_standing --static --backup ...

Needs trimesh (and pycollada for .dae meshes) for mesh collisions. models/ is published to Hugging Face, not git:
note the change in config/model_assets.yaml (changes) and republish.
"""
import argparse
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import layout, model_inertia  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='+', help='model names under models/')
    ap.add_argument('--backup', required=True, help='directory for the original model.sdf files (outside models/)')
    ap.add_argument('--static', action='store_true', help='make the models static instead')
    ap.add_argument('--mass', nargs='*', default=[], metavar='LINK=KG', help='mass for links that have none')
    ap.add_argument('--all-links', action='store_true', help='recompute every dynamic link, not only reported ones')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args(argv)
    backup = Path(args.backup).expanduser().resolve()
    if layout.MODELS_DIR.resolve() in [backup, *backup.parents]:
        ap.error('--backup must be outside models/ (models/ is published)')
    mass_for = {k: float(v) for k, v in (m.split('=', 1) for m in args.mass)}
    for name in args.models:
        sdf = layout.MODELS_DIR / name / 'model.sdf'
        old = sdf.read_text()
        if args.static:
            new, done = model_inertia.set_static(old), [('-', 'static')]
        else:
            only = None if args.all_links else {link for link, _, _ in model_inertia.model_problems(sdf)}
            new, done = model_inertia.fixed_text(sdf, mass_for, only)
        for link, what in done:
            print('%s link %s: %s' % (name, link, what))
        if new == old or args.dry_run:
            continue
        (backup / name).mkdir(parents=True, exist_ok=True)
        if not (backup / name / 'model.sdf').exists():
            shutil.copy2(sdf, backup / name / 'model.sdf')
        sdf.write_text(new)
    return 0


if __name__ == '__main__':
    sys.exit(main())
