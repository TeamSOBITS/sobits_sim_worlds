#!/usr/bin/env python3
"""Download exported USD / MJCF / SDF / robot assets from a Hugging Face dataset.

Worlds are world layouts (ADR 0006): the download fetches layouts/<world>.yaml, then the shells and the models each
layout places, and composes the worlds into dest (sdf/, usd/, mjcf/, the paths the launches read; the launches
compose again from the shells, so this only makes the files there). Public repos need no token; HF_TOKEN is used if
set. Private worlds: --repo-id team-sobits/sobits_sim_assets_private (their public models come from the public
dataset: download those worlds' models from it too). Examples:
  python3 scripts/download_sim_assets.py --formats usd
  python3 scripts/download_sim_assets.py --worlds rcw2026_arena \\
      --models rcw26_shelf
  python3 scripts/download_sim_assets.py --formats usd,mjcf --robots sobit_home
"""
import argparse
import sys
from pathlib import Path

from huggingface_hub import snapshot_download

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import layout  # noqa: E402


def robot_patterns(formats, robots):
    return [p for r in robots for p in layout.robot_patterns(r, formats)]


def patterns(formats, worlds, models, robots=()):
    """allow_patterns of the first download: formats narrowed to the given worlds' layouts and to models / robots.
    The shells and models of the worlds follow once their layouts are here (layout_patterns).

    --robots alone fetches only those robots (worlds/models are skipped).
    """
    if robots and not worlds and not models:
        return [layout.MANIFEST] + robot_patterns(formats, robots)
    if not worlds and not models:
        return ['%s/*' % f for f in formats] + ['%s/*' % layout.LAYOUTS, 'robots/*.json', layout.MANIFEST]
    pats = [layout.MANIFEST] + robot_patterns(formats, robots)
    for w in worlds:
        pats.append(layout.layout_file(w).as_posix())
        for fmt in formats:  # a world that is not a layout (empty) is still a full world file
            pats += layout.world_patterns(fmt, w)
    if 'usd' in formats and worlds:  # textures of full world USDs
        pats.append(layout.MATERIALS + '/*')
    for fmt in formats:
        for m in models:
            pats += layout.model_patterns(fmt, m)
    return pats


def layout_patterns(root, formats, worlds):
    """Patterns of the shells (both closed variants; USD textures) and models of the downloaded layouts."""
    from sobits_sim_worlds.worldgen import compose, layout as world_layout
    pats = []
    for w in worlds:
        lay = world_layout.load(w, root / layout.LAYOUTS)
        for closed in (False, True):
            shell = world_layout.variant(lay, closed)[2]
            pats += [p for f in formats for p in layout.shell_patterns(f, shell)]
        if 'usd' in formats:
            pats.append('usd/shells/materials/*')
        pats += [p for f in formats for m in compose.model_uris([lay]) for p in layout.model_patterns(f, m)]
    return sorted(set(pats))


def compose_worlds(root, formats, worlds):
    """Compose each downloaded layout world (both closed variants where its shell has one) into root."""
    from sobits_sim_worlds.worldgen import compose, layout as world_layout
    done, failed = [], []
    for w in worlds:
        lay = world_layout.load(w, root / layout.LAYOUTS)
        variants = {world_layout.variant(lay, c)[0] for c in (False, True)}
        for closed in sorted(variants):
            for fmt in formats:
                try:
                    done.append(compose.world(fmt, lay, closed, root, sdf_export=True))
                except (OSError, ValueError, RuntimeError) as exc:
                    failed.append('%s %s%s: %s' % (fmt, w, ' closed' if closed else '', exc))
    for f in failed:
        print('compose failed: %s' % f, file=sys.stderr)
    print('composed %d world files' % len(done))
    return not failed


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--repo-id', default=layout.REPO_ID)
    ap.add_argument('--revision', default='main')
    ap.add_argument('--dest', type=Path, default=layout.EXPORT_DIR)
    ap.add_argument('--formats', default='usd,mjcf,sdf',
                    help='comma list of usd,mjcf,sdf')
    ap.add_argument('--worlds', nargs='+', default=[], metavar='NAME')
    ap.add_argument('--models', nargs='+', default=[], metavar='NAME')
    ap.add_argument('--robots', nargs='+', default=[], metavar='NAME',
                    help='robot assets (usd/mjcf per --formats + provenance)')
    ap.add_argument('--show-patterns', action='store_true',
                    help='print the allow_patterns and exit')
    ap.add_argument('--force', action='store_true',
                    help='overwrite existing files')
    args = ap.parse_args(argv)
    formats = [f for f in args.formats.split(',') if f]
    bad = [f for f in formats if f not in layout.FORMATS]
    if bad:
        ap.error('unknown format(s): %s' % ', '.join(bad))

    pats = patterns(formats, args.worlds, args.models, args.robots)
    if args.show_patterns:
        print('\n'.join(pats))
        return 0
    get = lambda allow: snapshot_download(  # noqa: E731
        repo_id=args.repo_id, repo_type='dataset', revision=args.revision,
        local_dir=args.dest, force_download=args.force, allow_patterns=allow)
    root = Path(get(pats))
    if args.robots:  # then the end effector / sensor modules each provenance json lists
        get([p for r in args.robots for p in layout.robot_patterns(r, formats, layout.robot_end_effectors(root, r))])
    worlds = args.worlds or sorted(p.stem for p in (root / layout.LAYOUTS).glob('*.yaml'))
    worlds = [w for w in worlds if (root / layout.layout_file(w)).is_file()]
    ok = True
    if worlds:  # the shells and models of the layouts, then the worlds composed from them
        more = layout_patterns(root, formats, worlds)
        if args.worlds or args.models:
            get(more)
        ok = compose_worlds(root, formats, worlds)
    files = [p for p in root.rglob('*')
             if p.is_file() and '.cache' not in p.parts]
    print('downloaded to %s' % root)
    for fmt in formats:
        sub = [p for p in files if p.relative_to(root).parts[0] == fmt]
        print('  %-5s %4d files, %7.1f MB' % (
            fmt, len(sub), sum(p.stat().st_size for p in sub) / 1e6))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
