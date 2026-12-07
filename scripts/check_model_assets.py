#!/usr/bin/env python3
"""Check config/model_assets.yaml against models/: every model has an entry and every entry a model; and
config/simready_assets.yaml against config/scenes/: every simready:// uri a scene uses is credited (ADR 0004).

Errors (exit 1): a model without an entry, a missing field or a bad value, a public entry whose licence
is unknown. Unconfirmed entries and entries whose model is not in models/ (not downloaded yet, or
deleted) are listed; with --publishable they are errors too (the publisher runs this before an upload,
and an upload makes the Hub match models/).

  python3 scripts/check_model_assets.py [--publishable]
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import layout  # noqa: E402
from sobits_sim_worlds.assets.registry import (SIMREADY_MANIFEST, load, local_models, problems,  # noqa: E402
                                               scene_simready_uris, simready_problems)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--publishable', action='store_true',
                    help='unconfirmed entries and models missing from models/ are errors')
    args = ap.parse_args(argv)
    entries = load()
    models = local_models() if layout.MODELS_DIR.is_dir() else list(entries)
    errors, pending = problems(entries, models, args.publishable)
    simready_entries = load(SIMREADY_MANIFEST)
    errors += simready_problems(simready_entries, scene_simready_uris())
    for p in pending:
        print('pending:', p)
    for e in errors:
        print('error:', e)
    vis = [e.get('visibility') for e in entries.values()]
    print(f'{len(entries)} entries: {vis.count("public")} public, {vis.count("private")} private, '
          f'{len(pending)} pending, {len(errors)} errors; {len(simready_entries)} SimReady credits')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
