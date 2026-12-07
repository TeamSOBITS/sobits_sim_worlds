#!/usr/bin/env python3
"""Upload export/ (USD, MJCF, SDF, robots) to a Hugging Face dataset repo.

Writes export/MANIFEST.json first. Token: env HF_TOKEN or the hf cache. Only these are uploaded (an allowlist;
anything else left in export/ stays local):
  worlds   the export/sdf/<world>.sdf stems, minus layout.PRIVATE_WORLDS: sdf, usd, mjcf/<world>/<world>.xml + assets/
  models   config/model_assets.yaml entries with visibility public
  robots   those with export/robots/<robot>.json
  usd/materials/, MANIFEST.json, README.md
Backups (*.bak*, bak_*/) and generated MuJoCo scenes (scene_*.xml, scene_*_plugins.yaml) never are. Files the
dataset does not have yet are listed and need --allow-new. The upload only adds and replaces files; --prune also deletes the dataset's world and
model files of the published formats that are not uploaded, never robots or the Gazebo models (models/,
publish_models.py). --private-worlds uploads only layout.PRIVATE_WORLDS, to the private dataset
(download_sim_assets.py --repo-id <private> --worlds ...).
Example:
  python3 scripts/publish_sim_assets.py --tag v1 --prune --dry-run
"""
import argparse
import datetime
import json
import shutil
import sys
from pathlib import Path

from huggingface_hub import CommitOperationDelete, HfApi, get_token
from huggingface_hub.utils import filter_repo_objects

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import layout, registry  # noqa: E402
from sobits_sim_worlds.assets.layout import git  # noqa: E402

CARD = layout.PKG / 'docs' / 'hf_dataset_card.md'
IGNORE = ['*_renders/*', '*.log', '*/__pycache__/*', '.cache/*']
# local backups, generated scenes, the on-demand caches (SimReady, ToxSam: never re-hosted)
NEVER = list(layout.BACKUPS) + ['mjcf/*/scene_*', layout.SIMREADY + '/*', layout.TOXSAM + '/*']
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


def publishable_worlds(export):
    """Worlds with an expanded SDF in the export, minus the private ones."""
    return sorted(p.stem for p in (export / 'sdf').glob('*.sdf') if not private_world(p.stem))


def private_world(world):
    return any(world == w or world == w + '_closed' for w in layout.PRIVATE_WORLDS)


def public_models(entries=None):
    """Models config/model_assets.yaml marks public."""
    entries = registry.load() if entries is None else entries
    return sorted(m for m, e in entries.items() if (e or {}).get('visibility') == 'public')


def upload_patterns(export, formats, robots=None, models=None):
    """(allow, ignore) patterns of the upload; robots=None keeps all robots, else only those; models=None reads
    the registry."""
    allow = [layout.MANIFEST, 'README.md']
    for w in publishable_worlds(export):
        allow += [pat for f in formats + ['sdf'] for pat in layout.world_own_patterns(f, w)]
    if 'usd' in formats:
        allow.append('%s/*' % layout.MATERIALS)
    for m in public_models() if models is None else models:
        allow += [pat for f in formats for pat in layout.model_patterns(f, m)]
    for r in robot_names(export):
        if robots is None or r in robots:
            allow += layout.robot_patterns(r, formats)
    return allow, list(IGNORE) + NEVER


def select_files(export, allow, ignore):
    """Files under export matching the upload patterns."""
    files = [p.relative_to(export).as_posix()
             for p in export.rglob('*') if p.is_file()]
    return sorted(filter_repo_objects(
        files, allow_patterns=allow, ignore_patterns=ignore))


def stale_files(remote, files, formats):
    """Dataset world and model files of the published formats that are not uploaded; robots are never stale."""
    keep = set(files) | {layout.MANIFEST, 'README.md'}  # both written just before the upload
    managed = ['%s/*' % f for f in formats + ['sdf']]
    return sorted(f for f in filter_repo_objects(remote, allow_patterns=managed)
                  if f not in keep and not f.startswith('robots/') and '/robots/' not in f)


def private_patterns(formats=layout.FORMATS):
    return {pat for w in layout.PRIVATE_WORLDS for f in formats for pat in layout.world_patterns(f, w)}


def publish_private_worlds(export, formats, dry_run):
    """Upload layout.PRIVATE_WORLDS (no MANIFEST, no card: the private repo's README is publish_models.py's)."""
    allow = sorted(private_patterns(formats + ['sdf']))
    files = select_files(export, allow, list(IGNORE) + NEVER)
    for f in files:
        print('%10d  %s' % ((export / f).stat().st_size, f))
    print('%d files -> %s' % (len(files), layout.PRIVATE_REPO_ID))
    if dry_run or not files:
        return 0
    token = get_token()
    if not token:
        sys.exit('error: no Hugging Face token; set HF_TOKEN or run `hf auth login`')
    # upload_folder, not upload_large_folder: the latter's export/.cache upload state is per path, not per repo, and
    # would skip files it already sent to the public dataset.
    HfApi(token=token).upload_folder(repo_id=layout.PRIVATE_REPO_ID, repo_type='dataset', folder_path=export,
                                     allow_patterns=allow, ignore_patterns=list(IGNORE) + NEVER,
                                     commit_message='private worlds: %s' % ', '.join(layout.PRIVATE_WORLDS))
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
    robot_files = [f for f in files if '/robots/' in f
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
        'worlds': len([f for f in files if f.startswith('sdf/')]),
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
        return publish_private_worlds(export, formats, args.dry_run)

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
