"""config/model_assets.yaml: where each Gazebo model under models/ comes from, its licence, public or private.

check_model_assets.py checks it, publish_models.py and download_models.py follow it.
"""
import yaml

from sobits_sim_worlds import sim_assets

MANIFEST = sim_assets.PKG / 'config' / 'model_assets.yaml'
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


def local_models(models_dir=sim_assets.MODELS_DIR):
    """Names of the model folders under models/."""
    return [p.name for p in models_dir.iterdir() if p.is_dir()] if models_dir.is_dir() else []
