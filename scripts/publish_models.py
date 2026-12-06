#!/usr/bin/env python3
"""Upload the Gazebo models (models/<model>/) to Hugging Face, public and private apart.

config/model_assets.yaml decides the repo of each model: visibility public goes to
team-sobits/sobits_sim_assets, private to team-sobits/sobits_sim_assets_private, both under
models/<model>/ with a models_attribution.md generated from the manifest. The repo's models/ is made to
match models/ here: files of models that were deleted or changed visibility are removed from it.
The private repo also gets docs/hf_private_card.md as its README.md (the public repo's README is the
export's card, uploaded by publish_sim_assets.py).
Refuses to run while check_model_assets.py --publishable reports errors.

git keeps only models/README.md; scripts/download_models.py brings the models back.
Token: env HF_TOKEN or the hf cache. Example:
  python3 scripts/publish_models.py --dry-run
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.model_assets import load, local_models, problems  # noqa: E402
from sobits_sim_worlds import sim_assets  # noqa: E402
from sobits_sim_worlds.sim_assets import git  # noqa: E402

CARDS = {'private': sim_assets.PKG / 'docs' / 'hf_private_card.md'}  # dataset card (README.md) by visibility
LICENSE_URLS = {
    'CC0-1.0': 'https://creativecommons.org/publicdomain/zero/1.0/',
    'CC-BY-4.0': 'https://creativecommons.org/licenses/by/4.0/',
    'BSD-3-Clause': 'https://opensource.org/license/bsd-3-clause',
}


def attribution(entries, visibility):
    """models_attribution.md of one repo: every model of that visibility with its origin and licence."""
    sha = git(sim_assets.PKG, 'rev-parse', '--short', 'HEAD') or 'unknown'
    lines = [f'# Model attribution ({visibility})', '',
             'Generated from config/model_assets.yaml of '
             f'[sobits_sim_worlds](https://github.com/TeamSOBITS/sobits_sim_worlds) at {sha}. '
             'models/<model>/ holds each Gazebo model (SDF, meshes, textures); '
             'the worlds that use them live in the GitHub repository.', '',
             '| Model | Title | Author | Licence | Source | Changes |',
             '|---|---|---|---|---|---|']
    for name, e in sorted(entries.items(), key=lambda kv: kv[0].lower()):
        if e.get('visibility') != visibility:
            continue
        lic = e.get('license', 'unknown')
        lic = f'[{lic}]({LICENSE_URLS[lic]})' if lic in LICENSE_URLS else lic
        src = f"[{e['source']}]({e['url']})" if e.get('url') else e.get('source', '')
        cells = [f'`{name}`', e.get('title', ''), e.get('author', ''), lic, src, e.get('changes', '')]
        lines.append('| ' + ' | '.join(str(c).replace('|', '\\|') for c in cells) + ' |')
    return '\n'.join(lines) + '\n'


def plan(entries, models_dir):
    """{repo_id: [paths relative to the package]} of the model files to upload."""
    out = {repo: [] for repo in sim_assets.MODEL_REPOS.values()}
    for model, files in sim_assets.model_files(models_dir).items():
        repo = sim_assets.MODEL_REPOS[entries[model]['visibility']]
        out[repo] += ['models/' + f for f in files]
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dry-run', action='store_true', help='list what would be uploaded; no upload')
    ap.add_argument('--only', choices=sorted(sim_assets.MODEL_REPOS), help='only the public or private repo')
    args = ap.parse_args(argv)
    pkg, models_dir = sim_assets.PKG, sim_assets.MODELS_DIR

    entries = load()
    errors, _ = problems(entries, local_models(models_dir), publishable=True)
    if errors:
        sys.exit('error: config/model_assets.yaml is not publishable:\n  ' + '\n  '.join(errors))
    todo = plan(entries, models_dir)
    for visibility, repo in sim_assets.MODEL_REPOS.items():
        if args.only and args.only != visibility:
            continue
        files = todo[repo]
        size = sum((pkg / f).stat().st_size for f in files)
        models = sorted({f.split('/')[1] for f in files})
        print(f'{repo} ({visibility}): {len(models)} models, {len(files)} files, {size / 1e6:.1f} MB '
              f'+ {sim_assets.MODEL_ATTRIBUTION}' + (' + README.md' if visibility in CARDS else ''))
        for m in models:
            mf = [f for f in files if f.split('/')[1] == m]
            print('  %-32s %3d files %8.1f MB' % (m, len(mf), sum((pkg / f).stat().st_size for f in mf) / 1e6))
    if args.dry_run:
        return 0

    from huggingface_hub import CommitOperationAdd, HfApi, get_token
    token = get_token()
    if not token:
        sys.exit('error: no Hugging Face token; set HF_TOKEN or run `hf auth login`')
    api = HfApi(token=token)
    sha = git(pkg, 'rev-parse', '--short', 'HEAD') or 'unknown'
    for visibility, repo in sim_assets.MODEL_REPOS.items():
        if args.only and args.only != visibility:
            continue
        # a new repo starts private: making one public is a decision taken on the Hub
        api.create_repo(repo, repo_type='dataset', private=True, exist_ok=True)
        api.upload_folder(
            repo_id=repo, repo_type='dataset', folder_path=pkg, allow_patterns=todo[repo],
            delete_patterns=['models/*'], commit_message=f'models from sobits_sim_worlds {sha}')
        ops = [CommitOperationAdd(sim_assets.MODEL_ATTRIBUTION, attribution(entries, visibility).encode())]
        if visibility in CARDS:
            ops.append(CommitOperationAdd('README.md', CARDS[visibility].read_bytes()))
        api.create_commit(repo_id=repo, repo_type='dataset', operations=ops,
                          commit_message=f'{sim_assets.MODEL_ATTRIBUTION}' + (' and README.md' if visibility in CARDS else '') + f' ({sha})')
        print(f'uploaded: https://huggingface.co/datasets/{repo}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
