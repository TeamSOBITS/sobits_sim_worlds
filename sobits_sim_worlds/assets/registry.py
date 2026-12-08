"""config/model_assets.yaml: where each Gazebo model under models/ comes from, its licence, public or private.
config/simready_assets.yaml: attribution of the NVIDIA SimReady assets the scenes use (ADR 0004).
config/toxsam_assets.yaml: recipes and attribution of the ToxSam models the scenes use (ADR 0005).

check_model_assets.py checks both, publish_models.py and download_models.py follow the first.
"""
from pathlib import Path

import numpy as np
import yaml

from sobits_sim_worlds.assets import layout
from sobits_sim_worlds.importers import simready, toxsam

MANIFEST = layout.PKG / 'config' / 'model_assets.yaml'
SIMREADY_MANIFEST = layout.PKG / 'config' / 'simready_assets.yaml'
SCENES_DIR = layout.PKG / 'config' / 'scenes'
SIMREADY_REQUIRED = ('title', 'author', 'license', 'revision', 'url', 'simulators')
TOXSAM_MANIFEST = toxsam.MANIFEST
TOXSAM_REQUIRED = ('collection', 'asset', 'revision', 'title', 'author', 'license', 'url', 'confirmed')
REQUIRED = ('source', 'author', 'license', 'visibility', 'confirmed')
SOURCES = {'own', 'lab', 'fuel', 'sketchfab', 'web', 'package', 'unknown'}
EXTERNAL = {'fuel', 'sketchfab', 'web', 'package'}  # need url and title for the attribution
# source: package: a model of another ROS package (field package) that world layouts place; its Gazebo model stays in
# that package, only its USD / MJCF exports are published (ADR 0006).


def load(path=MANIFEST):
    return yaml.safe_load(path.read_text()) or {}


def package_models(entries):
    """Entries of models that are not in models/: other packages' (source: package) and the Fuel models world
    layouts place by URL (source: fuel with a uri, exported as fuel_<name>)."""
    return {m for m, e in entries.items()
            if (e or {}).get('source') == 'package' or ((e or {}).get('source') == 'fuel' and (e or {}).get('uri'))}


def problems(entries, models, publishable=False):
    errors, pending = [], []
    for m in sorted(set(models) - set(entries)):
        errors.append(f'{m}: model without an entry in {MANIFEST.name}')
    # publishing mirrors models/: a missing model would be deleted (package models live in their own package)
    for m in sorted(set(entries) - set(models) - package_models(entries)):
        (errors if publishable else pending).append(
            f'{m}: entry without a model in models/ (deleted, or not downloaded: scripts/download_models.py)')
    for m, e in sorted(entries.items()):
        e = e or {}
        errors += [f'{m}: missing {k}' for k in REQUIRED if k not in e]
        if e.get('source') not in SOURCES:
            errors.append(f'{m}: source must be one of {sorted(SOURCES)}')
        if e.get('visibility') not in ('public', 'private'):
            errors.append(f'{m}: visibility must be public or private')
        if e.get('source') == 'package' and not e.get('package'):
            errors.append(f'{m}: a package model needs package (the ROS package that has it)')
        if e.get('uri') and e.get('source') == 'fuel':
            from sobits_sim_worlds.assets import fuel
            if not fuel.is_fuel(e['uri']) or fuel.model_name(e['uri']) != m:
                errors.append(f'{m}: uri must be a Fuel model URL whose exported name is {m}')
        if e.get('source') == 'package' and m in models:
            errors.append(f'{m}: source package, but models/{m} exists')
        if e.get('source') in EXTERNAL and not (e.get('url') and e.get('title')):
            errors.append(f'{m}: a {e.get("source")} model needs url and title')
        if e.get('visibility') == 'public' and e.get('license') in (None, 'unknown'):
            errors.append(f'{m}: public with an unknown licence')
        if e.get('confirmed') is not True:
            (errors if publishable else pending).append(f'{m}: not confirmed ({e.get("note", "")})')
    return errors, pending


def local_models(models_dir=layout.MODELS_DIR):
    """Names of the model folders under models/."""
    return [p.name for p in models_dir.iterdir() if p.is_dir()] if models_dir.is_dir() else []


def scene_uris(scheme, scenes_dir=SCENES_DIR):
    """{uri: [scene file names]} of every uri: <scheme>... in config/scenes/*.yaml."""
    found = {}

    def walk(node, name):
        if isinstance(node, dict):
            uri = node.get('uri')
            if isinstance(uri, str) and uri.startswith(scheme):
                found.setdefault(uri, []).append(name)
            for value in node.values():
                walk(value, name)
        elif isinstance(node, list):
            for value in node:
                walk(value, name)
    for path in sorted(Path(scenes_dir).glob('*.yaml')):
        walk(yaml.safe_load(path.read_text()), path.name)
    return found


def scene_simready_uris(scenes_dir=SCENES_DIR):
    """{simready uri: [scene file names]} of every uri: simready://... in config/scenes/*.yaml."""
    return scene_uris(simready.SCHEME, scenes_dir)


def scene_toxsam_uris(scenes_dir=SCENES_DIR):
    """{toxsam uri: [scene file names]} of every uri: toxsam://... in config/scenes/*.yaml."""
    return scene_uris(toxsam.SCHEME, scenes_dir)


def inertia_problems(value):
    """Errors of a pinned mass distribution {com: [x, y, z], inertia: [ixx, iyy, izz, ixy, ixz, iyz], mass?}."""
    if not isinstance(value, dict):
        return ['must be a mapping with com and inertia']
    com, tensor, mass = value.get('com'), value.get('inertia'), value.get('mass', 1.0)
    errors = []
    if not (isinstance(com, list) and len(com) == 3 and all(isinstance(v, (int, float)) for v in com)):
        errors.append('com must be [x, y, z]')
    if not (isinstance(tensor, list) and len(tensor) == 6 and all(isinstance(v, (int, float)) for v in tensor)):
        return errors + ['inertia must be [ixx, iyy, izz, ixy, ixz, iyz]']
    if not (isinstance(mass, (int, float)) and mass > 0):
        errors.append('mass must be positive')
    xx, yy, zz, xy, xz, yz = tensor
    w = np.linalg.eigvalsh([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    if w[0] <= 0:
        errors.append('inertia is not positive definite')
    elif w[0] + w[1] < w[2] * (1 - 1e-3):
        errors.append('principal moments break the triangle inequality')
    return errors


def simready_problems(entries, uris):
    """Errors of config/simready_assets.yaml: bad entries, and scene uris without a matching entry."""
    errors = []
    for asset, e in sorted(entries.items()):
        e = e or {}
        errors += [f'simready {asset}: missing {k}' for k in SIMREADY_REQUIRED if k not in e]
        if e.get('license') in (None, 'unknown'):
            errors.append(f'simready {asset}: unknown licence')
        if not set(e.get('simulators') or []) <= set(simready.SIMS):
            errors.append(f'simready {asset}: simulators must be among {list(simready.SIMS)}')
        if 'inertia' in e:
            errors += [f'simready {asset}: inertia {p}' for p in inertia_problems(e['inertia'])]
    for uri, scenes in sorted(uris.items()):
        try:
            asset, revision = simready.parse_uri(uri)
        except ValueError as exc:
            errors.append(f'{", ".join(scenes)}: {exc}')
            continue
        entry = entries.get(asset)
        if entry is None:
            errors.append(f'{", ".join(scenes)}: {uri} has no entry in {SIMREADY_MANIFEST.name}')
        elif entry.get('revision') != revision:
            errors.append(f'{", ".join(scenes)}: {uri} is revision {revision}, {SIMREADY_MANIFEST.name} credits '
                          f'{entry.get("revision")}')
    return errors


def toxsam_problems(entries, uris):
    """(errors, pending) of config/toxsam_assets.yaml: bad recipes, scene uris without an entry; unconfirmed
    entries are pending (an entry a scene uses must be confirmed)."""
    errors, pending = [], []
    for name, e in sorted(entries.items()):
        e = e or {}
        try:
            toxsam.parse_uri(toxsam.SCHEME + str(name))
        except ValueError as exc:
            errors.append(f'toxsam {name}: {exc}')
        errors += [f'toxsam {name}: missing {k}' for k in TOXSAM_REQUIRED if k not in e]
        if e.get('license') in (None, 'unknown'):
            errors.append(f'toxsam {name}: unknown licence')
        if len([k for k in ('height', 'length', 'scale') if e.get(k)]) != 1:
            errors.append(f'toxsam {name}: give exactly one of height, length, scale')
        mass = e.get('mass')
        if not e.get('static') and not (isinstance(mass, (int, float)) and mass > 0):
            errors.append(f'toxsam {name}: a dynamic model needs mass (kg), or static: true')
        if e.get('confirmed') is not True:
            pending.append(f'toxsam {name}: not confirmed ({e.get("note", "")})')
    for uri, scenes in sorted(uris.items()):
        try:
            name = toxsam.parse_uri(uri)
        except ValueError as exc:
            errors.append(f'{", ".join(scenes)}: {exc}')
            continue
        if name not in entries:
            errors.append(f'{", ".join(scenes)}: {uri} has no entry in {TOXSAM_MANIFEST.name}')
        elif (entries[name] or {}).get('confirmed') is not True:
            errors.append(f'{", ".join(scenes)}: {uri} is not confirmed in {TOXSAM_MANIFEST.name}')
    return errors, pending
