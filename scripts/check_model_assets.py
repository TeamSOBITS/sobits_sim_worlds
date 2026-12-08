#!/usr/bin/env python3
"""Check config/model_assets.yaml against models/: every model has an entry and every entry a model; and
config/simready_assets.yaml against config/tasks/: every simready:// uri a scene uses is credited (ADR 0004);
config/toxsam_assets.yaml: valid recipes, and every toxsam:// uri a scene uses has a confirmed one (ADR 0005);
the <inertial> of every dynamic link in models/ (assets.model_inertia); and what the randomizers read:
config/object_catalog.yaml (every object has a category and a radius, every ycb_* model is listed) and
config/model_surfaces.yaml (every static model of the world layouts is listed), and the tasks of config/tasks (and
of each --tasks-dir, e.g. another package's config/tasks): each file is one task (a file with presets: or
active_preset: is an error), and on a world layout its random: block is valid and every on_surface and random:
surface names a model of the world and a surface that model has.

Errors (exit 1): a model without an entry, a missing field or a bad value, a public entry whose licence
is unknown. Unconfirmed entries and entries whose model is not in models/ (not downloaded yet, or
deleted) are listed; with --publishable they are errors too (the publisher runs this before an upload,
and an upload makes the Hub match models/). Inertia: a dynamic link without a mass or <inertia>, or with an inertia
no body can have, is an error (scripts/fix_model_inertia.py computes one from the collisions); one off from its
collision geometry is a warning. Mesh collisions are read with trimesh when it is installed.

  python3 scripts/check_model_assets.py [--publishable] [--tasks-dir <dir>]...
"""
import argparse
import importlib.util
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import layout, model_inertia  # noqa: E402
from sobits_sim_worlds.assets.registry import (SIMREADY_MANIFEST, TOXSAM_MANIFEST, load,  # noqa: E402
                                               local_models, problems, scene_simready_uris, scene_toxsam_uris,
                                               simready_problems, toxsam_problems)
from sobits_sim_worlds.worldgen import catalog, placement  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--publishable', action='store_true',
                    help='unconfirmed entries and models missing from models/ are errors')
    ap.add_argument('--tasks-dir', action='append', default=[],
                    help="another folder of tasks to check too (e.g. a package's config/tasks); repeatable")
    args = ap.parse_args(argv)
    entries = load()
    models = local_models() if layout.MODELS_DIR.is_dir() else list(entries)
    errors, pending = problems(entries, models, args.publishable)
    simready_entries = load(SIMREADY_MANIFEST)
    errors += simready_problems(simready_entries, scene_simready_uris())
    toxsam_entries = load(TOXSAM_MANIFEST)
    toxsam_errors, toxsam_pending = toxsam_problems(toxsam_entries, scene_toxsam_uris())
    errors += toxsam_errors
    pending += toxsam_pending
    warnings = []
    for level, message in catalog.problems() + placement.problems(args.tasks_dir):
        (errors if level == 'error' else warnings).append(message)
    for sdf in sorted(layout.MODELS_DIR.glob('*/model.sdf')) if layout.MODELS_DIR.is_dir() else []:
        for link, level, message in model_inertia.model_problems(sdf):
            line = f'{sdf.parent.name} link {link}: inertia: {message}'
            (errors if level == 'error' else warnings).append(line)
    if importlib.util.find_spec('trimesh') is None:
        print('note: trimesh not installed: mesh collisions not read, so only box / cylinder / sphere inertia checked')
    for w in warnings:
        print('warning:', w)
    for p in pending:
        print('pending:', p)
    for e in errors:
        print('error:', e)
    vis = [e.get('visibility') for e in entries.values()]
    print(f'{len(entries)} entries: {vis.count("public")} public, {vis.count("private")} private, '
          f'{len(pending)} pending, {len(errors)} errors, {len(warnings)} warnings; '
          f'{len(simready_entries)} SimReady credits, {len(toxsam_entries)} ToxSam recipes')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
