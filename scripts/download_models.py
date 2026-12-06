#!/usr/bin/env python3
"""Download the Gazebo models from Hugging Face into models/.

Run once after cloning (and after model changes), before colcon build: git does not hold the models. Public models come from team-sobits/sobits_sim_assets without a token; private
ones from team-sobits/sobits_sim_assets_private need access to the team-sobits organization
(`hf auth login` or HF_TOKEN). Without it they are skipped with a warning and the exit status stays 0
(the worlds that include them, rcw2026_hri and restaurant, load without those models), unless --models
asked for one of them by name. Examples:
  python3 scripts/download_models.py
  python3 scripts/download_models.py --public-only
  python3 scripts/download_models.py --models rcw26_shelf owada_standing
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.model_assets import load  # noqa: E402
from sobits_sim_worlds import sim_assets  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--revision', default='main')
    ap.add_argument('--models', nargs='+', metavar='NAME', help='only these models (default: all)')
    ap.add_argument('--public-only', action='store_true', help='skip the private repo')
    ap.add_argument('--force', action='store_true', help='download again even if the files are present')
    args = ap.parse_args(argv)

    from huggingface_hub import HfApi, snapshot_download
    from huggingface_hub.errors import GatedRepoError, HfHubHTTPError, RepositoryNotFoundError
    from huggingface_hub.utils import filter_repo_objects

    entries = load()
    unknown = set(args.models or []) - set(entries)
    if unknown:
        sys.exit('error: not in config/model_assets.yaml: ' + ', '.join(sorted(unknown)))
    failed = 0
    for visibility, repo in sim_assets.MODEL_REPOS.items():
        names = sorted(m for m, e in entries.items()
                       if e.get('visibility') == visibility and (not args.models or m in args.models))
        if not names or (visibility == 'private' and args.public_only):
            continue
        pats = ['models/*'] if not args.models else ['models/%s/*' % m for m in names]
        try:  # snapshot_download into an existing local_dir does not fail on a repo it cannot reach
            remote = HfApi().list_repo_files(repo, repo_type='dataset', revision=args.revision)
        except (RepositoryNotFoundError, GatedRepoError, HfHubHTTPError) as exc:
            optional = visibility == 'private' and not args.models  # non-members get everything else
            failed += 0 if optional else len(names)
            print(f'warning: {repo}: {type(exc).__name__}; {len(names)} {visibility} models missing'
                  + (' (needs team-sobits access: `hf auth login` or HF_TOKEN; '
                     'use --public-only to skip them)' if visibility == 'private' else ''),
                  file=sys.stderr)
            continue
        files = list(filter_repo_objects(remote, allow_patterns=pats))
        snapshot_download(repo_id=repo, repo_type='dataset', revision=args.revision,
                          local_dir=sim_assets.PKG, allow_patterns=pats, force_download=args.force)
        print(f'{repo}: {len(files)} files of {len({f.split("/")[1] for f in files})} {visibility} models')
    have = sim_assets.model_files()
    print('models/: %d models, %.1f MB' % (
        len(have), sum((sim_assets.MODELS_DIR / f).stat().st_size for fs in have.values() for f in fs) / 1e6))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
