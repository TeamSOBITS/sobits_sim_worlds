#!/usr/bin/env python3
"""Check config/model_assets.yaml against models/: every model has an entry and every entry a model.

Errors (exit 1): a model without an entry, a missing field or a bad value, a public entry whose licence
is unknown. Unconfirmed entries and entries whose model is not in models/ (not downloaded yet, or
deleted) are listed; with --publishable they are errors too (the publisher runs this before an upload,
and an upload makes the Hub match models/).

  python3 scripts/check_model_assets.py [--publishable]
"""
import argparse
import sys
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
MANIFEST = PKG / 'config' / 'model_assets.yaml'
MODELS = PKG / 'models'
REQUIRED = ('source', 'author', 'license', 'visibility', 'confirmed')
SOURCES = {'own', 'lab', 'fuel', 'sketchfab', 'web', 'unknown'}
EXTERNAL = {'fuel', 'sketchfab', 'web'}  # need url and title for the attribution


def load(path=MANIFEST):
    return yaml.safe_load(path.read_text()) or {}


def problems(entries, models, publishable=False):
    errors, pending = [], []
    for m in sorted(set(models) - set(entries)):
        errors.append(f'{m}: model without an entry in {MANIFEST.name}')
    for m in sorted(set(entries) - set(models)):  # publishing mirrors models/: a missing model would be deleted
        (errors if publishable else pending).append(
            f'{m}: entry without a model in models/ (deleted, or not downloaded: scripts/download_models.py)')
    for m, e in sorted(entries.items()):
        e = e or {}
        errors += [f'{m}: missing {k}' for k in REQUIRED if k not in e]
        if e.get('source') not in SOURCES:
            errors.append(f'{m}: source must be one of {sorted(SOURCES)}')
        if e.get('visibility') not in ('public', 'private'):
            errors.append(f'{m}: visibility must be public or private')
        if e.get('source') in EXTERNAL and not (e.get('url') and e.get('title')):
            errors.append(f'{m}: a {e.get("source")} model needs url and title')
        if e.get('visibility') == 'public' and e.get('license') in (None, 'unknown'):
            errors.append(f'{m}: public with an unknown licence')
        if e.get('confirmed') is not True:
            (errors if publishable else pending).append(f'{m}: not confirmed ({e.get("note", "")})')
    return errors, pending


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--publishable', action='store_true',
                    help='unconfirmed entries and models missing from models/ are errors')
    args = ap.parse_args(argv)
    entries = load()
    models = [p.name for p in MODELS.iterdir() if p.is_dir()] if MODELS.is_dir() else list(entries)
    errors, pending = problems(entries, models, args.publishable)
    for p in pending:
        print('pending:', p)
    for e in errors:
        print('error:', e)
    vis = [e.get('visibility') for e in entries.values()]
    print(f'{len(entries)} entries: {vis.count("public")} public, {vis.count("private")} private, '
          f'{len(pending)} pending, {len(errors)} errors')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
