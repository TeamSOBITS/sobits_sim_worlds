#!/usr/bin/env python3
"""Upload export/ (USD, MJCF, SDF, robots) to a Hugging Face dataset repo.

Writes export/MANIFEST.json first. Token: env HF_TOKEN or the hf cache. Only these are uploaded (an allowlist;
anything else left in export/ stays local):
  layouts  world layouts (ADR 0006) in export/layouts/ and in git, minus layout.PRIVATE_WORLDS and
           UNPUBLISHED_WORLDS: layouts/<world>.yaml, the shells of its variants (sdf, usd + the textures they use,
           mjcf/shells/<shell>/) and the models it places (all must be public); no composed worlds
  worlds   full world files (none in the package since every world is a layout): sdf, usd,
           mjcf/<world>/<world>.xml + assets/
  models   config/model_assets.yaml entries with visibility public
  robots   those with export/robots/<robot>.json, with the end_effectors/<module>/ dirs it lists
  usd/materials/, MANIFEST.json, README.md
Backups (*.bak*, bak_*/) and generated MuJoCo scenes (scene_*.xml, scene_*_plugins.yaml) never are. Files the
dataset does not have yet are listed and need --allow-new. The upload only adds and replaces files; --prune also deletes the dataset's world and
model files of the published formats that are not uploaded, never robots or the Gazebo models (models/,
publish_models.py): with layouts, the full world files of earlier uploads. --private-worlds uploads only
layout.PRIVATE_WORLDS (layouts, shells, private models) to the private dataset; with --prune it deletes their full
world files there (download_sim_assets.py --repo-id <private> --worlds ...).
Example:
  python3 scripts/publish_sim_assets.py --tag v1 --prune --dry-run
"""
import argparse
import datetime
import json
import re
import shutil
import sys
from pathlib import Path

from huggingface_hub import CommitOperationDelete, HfApi, get_token
from huggingface_hub.utils import filter_repo_objects

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import layout, registry  # noqa: E402
from sobits_sim_worlds.assets.layout import git  # noqa: E402
from sobits_sim_worlds.worldgen import compose, layout as world_layout  # noqa: E402

CARD = layout.PKG / 'docs' / 'hf_dataset_card.md'
IGNORE = ['*_renders/*', '*.log', '*/__pycache__/*', '.cache/*']
# local backups, generated scenes, the on-demand caches (SimReady, ToxSam: never re-hosted)
NEVER = list(layout.BACKUPS) + ['mjcf/*/scene_*', layout.SIMREADY + '/*', layout.TOXSAM + '/*', layout.PRIMITIVE + '/*',
         layout.SPAWN + '/*', layout.SPAWN_USD + '/*']
# (absolute paths) + plugins, the SimReady cache (ADR 0004: not ours to re-host)


def driver_command(export):
    """First 'command:' line of the newest export*.log, else 'unknown'."""
    logs = sorted(export.glob('export*.log'), key=lambda p: p.stat().st_mtime)
    for log in reversed(logs):
        for line in log.read_text(errors='replace').splitlines()[:3]:
            if line.startswith('command:'):
                return line[len('command:'):].strip()
    return 'unknown'


def robot_names(export):
    return sorted(p.stem for p in (export / 'robots').glob('*.json'))


def tracked_layouts():
    """Layout names in git (config/worlds/*.yaml): local, untracked layouts are never published."""
    out = git(layout.PKG, 'ls-files', 'config/worlds') or ''
    return {Path(f).stem for f in out.split() if f.endswith('.yaml')}


def published(world):
    return not private_world(world) and world not in layout.UNPUBLISHED_WORLDS


def layout_worlds(export, private=False):
    """Layout worlds of the export (layouts/<world>.yaml): the public ones (tracked in git, so local layouts never go
    out), or with private the PRIVATE_WORLDS (their layouts are kept out of git on purpose)."""
    names = sorted(p.stem for p in (export / layout.LAYOUTS).glob('*.yaml'))
    if private:
        return [w for w in names if private_world(w)]
    tracked = tracked_layouts()
    return [w for w in names if w in tracked and published(w)]


def publishable_worlds(export):
    """Full world exports (export/sdf/<world>.sdf) that are not composed from a layout (empty), minus the private
    and unpublished ones."""
    composed = set(world_layout.names()) | {p.stem for p in (export / layout.LAYOUTS).glob('*.yaml')}
    return sorted(p.stem for p in (export / 'sdf').glob('*.sdf')
                  if published(p.stem) and p.stem not in composed
                  and not (p.stem.endswith('_closed') and p.stem[:-len('_closed')] in composed))


def private_world(world):
    return any(world == w or world == w + '_closed' for w in layout.PRIVATE_WORLDS)


def usd_textures(export, rel):
    """Textures the USD export/<rel> references in its materials/ folder, relative to the export."""
    path = export / rel
    if not path.is_file():
        return []
    base = path.parent
    refs = set(re.findall(r'@(materials/[^@]+)@', path.read_text()))
    return sorted((base / r).relative_to(export).as_posix() for r in refs)


def usd_shell_textures(export, shell):
    """Textures a shell USD references (usd/shells/materials/...), relative to the export."""
    return usd_textures(export, layout.shell_file('usd', shell))


def layout_patterns(export, world, formats, visibility='public', entries=None):
    """Dataset patterns of a layout world (ADR 0006): its layout, the shells of its variants that were exported (USD
    with their textures) and the models it places; raises if a model is not registered with this visibility."""
    entries = registry.load() if entries is None else entries
    lay = world_layout.load(world, export / layout.LAYOUTS)
    pats = [layout.layout_file(world).as_posix()]
    for closed in (False, True):
        shell = world_layout.variant(lay, closed)[2]
        if not (export / layout.shell_file('sdf', shell)).is_file():
            continue
        pats += [pat for f in formats + ['sdf'] for pat in layout.shell_patterns(f, shell)]
        if 'usd' in formats:
            pats += usd_shell_textures(export, shell)
    wrong = []
    for m in compose.model_uris([lay]):
        vis = (entries.get(m) or {}).get('visibility')
        if vis == visibility:
            pats += [pat for f in formats for pat in layout.model_patterns(f, m)]
        elif not (visibility == 'private' and vis == 'public'):  # a private world may place public models
            wrong.append('%s (%s)' % (m, vis or 'not in config/model_assets.yaml'))
    if wrong:
        raise ValueError('world %s places models that are not %s: %s' % (world, visibility, ', '.join(wrong)))
    return sorted(dict.fromkeys(pats))


def public_models(entries=None):
    """Models config/model_assets.yaml marks public."""
    entries = registry.load() if entries is None else entries
    return sorted(m for m, e in entries.items() if (e or {}).get('visibility') == 'public')


def upload_patterns(export, formats, robots=None, models=None):
    """(allow, ignore) patterns of the upload; robots=None keeps all robots, else only those; models=None reads
    the registry."""
    allow = [layout.MANIFEST, 'README.md']
    for w in layout_worlds(export):
        allow += layout_patterns(export, w, formats)
    for w in publishable_worlds(export):
        allow += [pat for f in formats + ['sdf'] for pat in layout.world_own_patterns(f, w)]
        if 'usd' in formats:  # only the usd/materials/ textures a published full world uses
            allow += usd_textures(export, layout.world_file('usd', w))
    for m in public_models() if models is None else models:
        allow += [pat for f in formats for pat in layout.model_patterns(f, m)]
    for r in robot_names(export):
        if robots is None or r in robots:
            allow += layout.robot_patterns(r, formats, layout.robot_end_effectors(export, r))
    return allow, list(IGNORE) + NEVER


def select_files(export, allow, ignore):
    """Files under export matching the upload patterns."""
    files = [p.relative_to(export).as_posix()
             for p in export.rglob('*') if p.is_file()]
    return sorted(filter_repo_objects(
        files, allow_patterns=allow, ignore_patterns=ignore))


def stale_files(remote, files, formats):
    """Dataset world and model files of the published formats that are not uploaded; robots and their modules are
    never stale."""
    keep = set(files) | {layout.MANIFEST, 'README.md'}  # both written just before the upload
    managed = ['%s/*' % f for f in formats + ['sdf']]
    return sorted(f for f in filter_repo_objects(remote, allow_patterns=managed)
                  if f not in keep and not f.startswith('robots/') and '/robots/' not in f
                  and '/end_effectors/' not in f)


def private_patterns(export, formats):
    """Upload patterns of the private worlds: their layouts, shells and private models (public ones are in the
    public dataset)."""
    return sorted({pat for w in layout_worlds(export, private=True)
                   for pat in layout_patterns(export, w, formats, visibility='private')})


def publish_private_worlds(export, formats, dry_run, prune=False, allow_new=False):
    """Upload layout.PRIVATE_WORLDS (no MANIFEST, no card: the private repo's README is publish_models.py's). prune:
    delete the private dataset's full world files of these worlds (before layouts, ADR 0006)."""
    allow = private_patterns(export, formats)
    files = select_files(export, allow, list(IGNORE) + NEVER)
    try:
        remote = HfApi(token=get_token()).list_repo_files(layout.PRIVATE_REPO_ID, repo_type='dataset')
    except Exception as exc:
        print('cannot list %s (%s)' % (layout.PRIVATE_REPO_ID, type(exc).__name__))
        remote = []
    new = new_files(remote, files)
    for f in files:
        print('%10d  %s%s' % ((export / f).stat().st_size, f, '  NEW' if f in new else ''))
    print('%d files -> %s' % (len(files), layout.PRIVATE_REPO_ID))
    stale = []
    if prune:
        full = [pat for w in layout.PRIVATE_WORLDS for f in formats + ['sdf'] for pat in layout.world_patterns(f, w)]
        stale = sorted(f for f in filter_repo_objects(remote, allow_patterns=full) if f not in set(files))
        for f in stale:
            print('    prune  %s' % f)
        print('%d stale files to delete' % len(stale))
    if new:
        print('%d files new to %s (marked NEW above)' % (len(new), layout.PRIVATE_REPO_ID))
        if not allow_new and not dry_run:
            sys.exit('error: new files need --allow-new')
    if dry_run or not (files or stale):
        return 0
    token = get_token()
    if not token:
        sys.exit('error: no Hugging Face token; set HF_TOKEN or run `hf auth login`')
    api = HfApi(token=token)
    # upload_folder, not upload_large_folder: the latter's export/.cache upload state is per path, not per repo, and
    # would skip files it already sent to the public dataset.
    if files:
        api.upload_folder(repo_id=layout.PRIVATE_REPO_ID, repo_type='dataset', folder_path=export,
                          allow_patterns=allow, ignore_patterns=list(IGNORE) + NEVER,
                          commit_message='private worlds: %s' % ', '.join(layout.PRIVATE_WORLDS))
    if stale:
        api.create_commit(repo_id=layout.PRIVATE_REPO_ID, repo_type='dataset',
                          commit_message='prune %d full world files (worlds are shells + layouts)' % len(stale),
                          operations=[CommitOperationDelete(path_in_repo=f) for f in stale])
    print('uploaded: https://huggingface.co/datasets/%s' % layout.PRIVATE_REPO_ID)
    return 0


def new_files(remote, files):
    """Files the dataset does not have yet (MANIFEST.json and README.md are rewritten every time)."""
    return set(files) - set(remote) - {layout.MANIFEST, 'README.md'}


def build_manifest(export, files):
    robots = {}
    for f in files:
        if f.startswith('robots/') and f.endswith('.json'):
            robots[Path(f).stem] = json.loads((export / f).read_text())
    models = {Path(f).parts[2] for f in files
              if f.split('/')[1:2] == ['models'] and len(Path(f).parts) > 3}
    robot_files = [f for f in files if '/robots/' in f or '/end_effectors/' in f
                   or f.startswith('robots/')]
    return {
        'date': datetime.datetime.now().astimezone().isoformat(
            timespec='seconds'),
        'sobits_sim_worlds': {
            'describe': git(layout.PKG, 'describe', '--always', '--dirty'),
            'sha': git(layout.PKG, 'rev-parse', 'HEAD')},
        'gz-usd': git(layout.PKG.parent / 'gz-usd', 'rev-parse', 'HEAD'),
        'gz-mujoco': git(layout.PKG.parent / 'gz-mujoco', 'rev-parse', 'HEAD'),
        'command': driver_command(export),
        'worlds': len([f for f in files if f.startswith(layout.LAYOUTS + '/')])
        + len([f for f in files if f.startswith('sdf/') and f.count('/') == 1]),
        'models': len(models),
        'robots': robots,
        'robot_count': len(robots),
        'robot_files': len(robot_files),
        'files': len(files),
        'total_bytes': sum((export / f).stat().st_size for f in files
                           if (export / f).exists()),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--repo-id', default=layout.REPO_ID)
    ap.add_argument('--export-dir', type=Path, default=layout.EXPORT_DIR)
    ap.add_argument('--tag', '--revision', dest='tag',
                    help='create this tag after the upload')
    ap.add_argument('--private', action='store_true')
    ap.add_argument('--private-worlds', action='store_true',
                    help='upload only layout.PRIVATE_WORLDS, to %s' % layout.PRIVATE_REPO_ID)
    ap.add_argument('--dry-run', action='store_true',
                    help='list files and sizes; no manifest, no upload')
    ap.add_argument('--formats', default='usd,mjcf')
    ap.add_argument('--prune', action='store_true',
                    help='delete dataset files of the published formats missing from the export')
    ap.add_argument('--robots', nargs='+', metavar='NAME',
                    help='only these robots (default: all in export/robots)')
    ap.add_argument('--allow-new', action='store_true',
                    help='upload files the dataset does not have yet (listed as NEW; review them first)')
    args = ap.parse_args(argv)
    export = args.export_dir.resolve()
    formats = [f for f in args.formats.split(',') if f]
    if not export.is_dir():
        sys.exit('error: %s does not exist' % export)
    if args.private_worlds:
        return publish_private_worlds(export, formats, args.dry_run, args.prune, args.allow_new)

    if CARD.is_file() and not args.dry_run:
        shutil.copyfile(CARD, export / 'README.md')
    unknown = set(args.robots or []) - set(robot_names(export))
    if unknown:
        sys.exit('error: no export/robots/<name>.json for: %s'
                 % ', '.join(sorted(unknown)))
    allow, ignore = upload_patterns(export, formats, args.robots)
    files = select_files(export, allow, ignore)
    if CARD.is_file() and 'README.md' not in files:
        files.append('README.md')  # dry-run: card is copied at upload
    manifest = build_manifest(export, files)
    try:
        remote = HfApi(token=get_token()).list_repo_files(args.repo_id, repo_type='dataset')
    except Exception as exc:  # a new repo has nothing yet
        print('cannot list %s (%s)' % (args.repo_id, type(exc).__name__))
        remote = []
    new = new_files(remote, files)
    for f in files:
        src = export / f if (export / f).exists() else CARD
        print('%10d  %s%s' % (src.stat().st_size, f, '  NEW' if f in new else ''))
    print('%d files, %.1f MB -> %s' % (
        len(files), manifest['total_bytes'] / 1e6, args.repo_id))
    print(json.dumps(manifest, indent=2))
    stale = []
    if args.prune:
        stale = stale_files(remote, files, formats)
        for f in stale:
            print('    prune  %s' % f)
        print('%d stale files to delete' % len(stale))
    if new:
        print('%d files new to %s (marked NEW above)' % (len(new), args.repo_id))
        if not args.allow_new and not args.dry_run:
            sys.exit('error: new files need --allow-new; check that each one may be public')
    if args.dry_run:
        return 0

    token = get_token()
    if not token:
        sys.exit('error: no Hugging Face token; set HF_TOKEN or run '
                 '`hf auth login`')
    (export / layout.MANIFEST).write_text(json.dumps(manifest, indent=2))
    api = HfApi(token=token)
    api.create_repo(args.repo_id, repo_type='dataset', exist_ok=True,
                    private=args.private)
    api.upload_large_folder(
        repo_id=args.repo_id, repo_type='dataset', folder_path=export,
        allow_patterns=allow, ignore_patterns=ignore)  # the same filter as select_files, not one pattern per file
    if stale:
        api.create_commit(
            repo_id=args.repo_id, repo_type='dataset', commit_message='prune %d files no longer exported' % len(stale),
            operations=[CommitOperationDelete(path_in_repo=f) for f in stale])
    if args.tag:
        api.create_tag(args.repo_id, tag=args.tag, repo_type='dataset')
    print('uploaded: https://huggingface.co/datasets/%s' % args.repo_id)
    return 0


if __name__ == '__main__':
    sys.exit(main())
