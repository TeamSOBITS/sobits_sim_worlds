"""ToxSam models on demand (ADR 0005): toxsam://<name> uris, their recipes and the local cache (stdlib + PyYAML).

A ToxSam model is never re-hosted on our Hugging Face datasets: config/toxsam_assets.yaml holds its recipe
(collection, asset, real size, mass) and attribution, and the files are built from the pinned ToxSam GLB on first
use. The cache (<asset root>/toxsam/, or $SOBITS_TOXSAM_ROOT; never published) holds:

  _index/<revision>/data/...        ToxSam index files (projects.json, assets/<project>.json)
  _files/<revision>/projects/...    the GLBs as downloaded
  <name>/model.sdf, model.config    Gazebo: one link, visual = the GLB (meshes/), convex collision parts
                                    (meshes/collision/), relative uris
  <name>/<name>.usda                Isaac: gz-usd sdf2usd of model.sdf
  <name>/<name>.xml                 MuJoCo: one free body (gz-mujoco sdf2mjcf of model.sdf, files under assets/;
                                    mujoco.scene pools it like mjcf/models/<m>/<m>.xml)
  <name>/toxsam.json                recipe, provenance and per-simulator status

Building needs numpy, scipy, trimesh, coacd (and mujoco for the check), so ensure() runs scripts/import_toxsam.py in
$SOBITS_TOXSAM_PYTHON (default ~/venvs/simready/bin/python, else this Python) with $SDF2USD_BIN / $SDF2MJCF_BIN /
$USD_PATH from the environment. A model is rebuilt when its recipe in config/toxsam_assets.yaml or BUILDER changes.
"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

SCHEME = 'toxsam://'
SIMS = ('isaac', 'mujoco', 'gz')
INFO = 'toxsam.json'
PKG = Path(__file__).resolve().parents[2]
MANIFEST = PKG / 'config' / 'toxsam_assets.yaml'
SCRIPT = PKG / 'scripts' / 'import_toxsam.py'
_NAME_RE = re.compile(r'^[a-z0-9][a-z0-9_]*$')  # cache entries starting with _ are downloads
# Version of the files toxsam_build writes; a new one rebuilds every cached model on next use.
BUILDER = 2  # 2: plain mesh collisions with vertex normals (no optimization="convex_hull")
# Fields of an entry that decide the built files (a change rebuilds the model).
RECIPE = ('collection', 'asset', 'revision', 'height', 'length', 'scale', 'mass', 'static', 'force',
          'coacd_threshold', 'max_hulls')


def is_toxsam(uri):
    return isinstance(uri, str) and uri.startswith(SCHEME)


def parse_uri(uri):
    """'toxsam://toxsam_coffee_mug' -> 'toxsam_coffee_mug' (an entry of config/toxsam_assets.yaml)."""
    if not is_toxsam(uri):
        raise ValueError('not a toxsam uri: %r' % (uri,))
    name = uri[len(SCHEME):].strip('/')
    if not _NAME_RE.match(name):
        raise ValueError('bad ToxSam model name in %r (lower case, digits, _)' % uri)
    return name


def entries(path=MANIFEST):
    """{name: entry} of config/toxsam_assets.yaml."""
    import yaml
    try:
        return yaml.safe_load(Path(path).read_text()) or {}
    except FileNotFoundError:
        return {}


def entry(name, path=MANIFEST):
    found = entries(path).get(name)
    if found is None:
        raise KeyError('no ToxSam model %r in %s' % (name, Path(path).name))
    return found


def recipe(e):
    """The fields of an entry that decide the built files, and the builder version."""
    return dict({k: e[k] for k in RECIPE if e.get(k) is not None}, builder=BUILDER)


def cache_root(asset_root=None):
    """$SOBITS_TOXSAM_ROOT, else <asset root>/toxsam (asset root: $SOBITS_SIM_ASSET_ROOT or export/)."""
    env = os.environ.get('SOBITS_TOXSAM_ROOT', '')
    if env:
        return Path(os.path.expanduser(env)).resolve()
    if asset_root is None:
        from sobits_sim_worlds.sim_control.profiles import default_asset_root
        asset_root = default_asset_root()
    return Path(asset_root) / 'toxsam'


def model_dir(name, root=None):
    return Path(root or cache_root()) / name


def sim_file(sim, name, root=None):
    """The file simulator `sim` loads for a model."""
    d = model_dir(name, root)
    return {'isaac': d / (name + '.usda'), 'mujoco': d / (name + '.xml'), 'gz': d / 'model.sdf'}[sim]


def info(name, root=None):
    """toxsam.json of a built model, or None."""
    try:
        return json.loads((model_dir(name, root) / INFO).read_text())
    except (OSError, ValueError):
        return None


def python():
    """Interpreter of the builder: $SOBITS_TOXSAM_PYTHON, ~/venvs/simready/bin/python, else this one."""
    env = os.environ.get('SOBITS_TOXSAM_PYTHON', '')
    if env:
        return os.path.expanduser(env)
    venv = Path.home() / 'venvs' / 'simready' / 'bin' / 'python'
    return str(venv) if venv.exists() else sys.executable


def status(name, sim, want, root=None):
    """'ok', 'failed: <reason>' or None (not built, or built from another recipe than want)."""
    data = info(name, root)
    if not data or data.get('recipe') != want:
        return None
    return data.get('status', {}).get(sim)


def ensure(uri, sim, asset_root=None, run=subprocess.run, manifest=MANIFEST):
    """Path of the file `sim` loads for a toxsam uri; builds the model first when needed.

    Raises KeyError for a name config/toxsam_assets.yaml does not list, RuntimeError when the build fails or the
    model does not work in that simulator."""
    if sim not in SIMS:
        raise ValueError('unknown simulator %r' % sim)
    name = parse_uri(uri)
    want = recipe(entry(name, manifest))
    root = cache_root(asset_root)
    path = sim_file(sim, name, root)
    state = status(name, sim, want, root)
    if state is None or not path.exists():
        cmd = [python(), '-I', str(SCRIPT), name, '--root', str(root), '--manifest', str(manifest)]
        proc = run(cmd, capture_output=True, text=True)
        if proc.returncode != 0:
            raise RuntimeError('import_toxsam.py %s failed (%s):\n%s' % (name, ' '.join(cmd), proc.stderr[-2000:]))
        state = status(name, sim, want, root)
    if state != 'ok':
        raise RuntimeError('ToxSam model %s is not available in %s: %s' % (name, sim, state))
    return path
