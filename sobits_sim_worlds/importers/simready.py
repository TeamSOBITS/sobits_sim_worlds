"""SimReady assets on demand (ADR 0004): simready://<asset>[@<revision>] uris and the local cache (stdlib only).

An asset is fetched from nvidia/simready-assets at a pinned revision when first used and never re-hosted. The cache
(<asset root>/simready/, or $SOBITS_SIMREADY_ROOT) holds per asset:

  _src/<revision>/<asset>/          the package as downloaded (LICENSE, metadata, root USD, payloads)
  <asset>/<asset>.usda              Isaac: the root USD, PhysX variant enabled, shifted so the rigid body frame is the
                                    entity frame
  <asset>/model.sdf, model.config   Gazebo: one link (gz-usd usd2sdf; meshes and textures under <asset>/gz/)
  <asset>/<asset>.xml               MuJoCo: one free body (gz-mujoco sdf2mjcf from model.sdf; files under
                                    <asset>/assets/; mujoco.scene pools it like mjcf/models/<m>/<m>.xml)
  <asset>/simready.json             provenance and per-simulator status

Building the files needs pxr and the converters, so ensure() runs scripts/import_simready.py in
$SOBITS_SIMREADY_PYTHON (a venv with usd-core, numpy, mujoco, huggingface_hub; default ~/venvs/simready/bin/python,
else this Python) with $USD2SDF_BIN / $SDF2MJCF_BIN / $USD_PATH from the environment.
"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

REPO_ID = 'nvidia/simready-assets'
# Pinned dataset revision (2026-12-07). A uri pins another one with simready://<asset>@<revision>.
REVISION = 'dd1221ce6cb796f5a62dc6534bf9e902c995bfb2'
SCHEME = 'simready://'
SIMS = ('isaac', 'mujoco', 'gz')
INFO = 'simready.json'
_ASSET_RE = re.compile(r'^[A-Za-z0-9_]+$')
_REV_RE = re.compile(r'^[0-9a-f]{40}$')
_BODY_RE = re.compile(r'string sobits_rigid_body = "([^"]+)"')
SCRIPT = Path(__file__).resolve().parents[2] / 'scripts' / 'import_simready.py'


def is_simready(uri):
    return isinstance(uri, str) and uri.startswith(SCHEME)


def parse_uri(uri):
    """'simready://dishware_mug_a01' -> ('dishware_mug_a01', REVISION); '...@<sha>' pins the revision."""
    if not is_simready(uri):
        raise ValueError('not a simready uri: %r' % (uri,))
    asset, _, revision = uri[len(SCHEME):].strip('/').partition('@')
    if not _ASSET_RE.match(asset):
        raise ValueError('bad SimReady asset name in %r' % uri)
    revision = revision or REVISION
    if not _REV_RE.match(revision):
        raise ValueError('a SimReady revision is a 40-hex commit sha: %r' % uri)
    return asset, revision


def cache_root(asset_root=None):
    """$SOBITS_SIMREADY_ROOT, else <asset root>/simready (asset root: $SOBITS_SIM_ASSET_ROOT or export/)."""
    env = os.environ.get('SOBITS_SIMREADY_ROOT', '')
    if env:
        return Path(os.path.expanduser(env)).resolve()
    if asset_root is None:
        from sobits_sim_worlds.sim_control.profiles import default_asset_root
        asset_root = default_asset_root()
    return Path(asset_root) / 'simready'


def source_dir(asset, revision=REVISION, root=None):
    """Directory of the downloaded package."""
    return Path(root or cache_root()) / '_src' / revision / asset


def asset_dir(asset, root=None):
    return Path(root or cache_root()) / asset


def sim_file(sim, asset, root=None):
    """The file simulator `sim` loads for an asset."""
    d = asset_dir(asset, root)
    return {'isaac': d / (asset + '.usda'), 'mujoco': d / (asset + '.xml'), 'gz': d / 'model.sdf'}[sim]


def info(asset, root=None):
    """simready.json of an imported asset, or None."""
    try:
        return json.loads((asset_dir(asset, root) / INFO).read_text())
    except (OSError, ValueError):
        return None


def rigid_body(usd_path):
    """Rigid body prim (relative to the model prim) an Isaac wrapper declares, or None."""
    try:
        match = _BODY_RE.search(Path(usd_path).read_text())
    except OSError:
        return None
    return match.group(1) if match else None


def python():
    """Interpreter of the importer: $SOBITS_SIMREADY_PYTHON, ~/venvs/simready/bin/python, else this one."""
    env = os.environ.get('SOBITS_SIMREADY_PYTHON', '')
    if env:
        return os.path.expanduser(env)
    venv = Path.home() / 'venvs' / 'simready' / 'bin' / 'python'
    return str(venv) if venv.exists() else sys.executable


def status(asset, sim, revision=REVISION, root=None):
    """'ok', 'failed: <reason>' or None (not imported at this revision)."""
    data = info(asset, root)
    if not data or data.get('revision') != revision:
        return None
    return data.get('status', {}).get(sim)


def ensure(uri, sim, asset_root=None, run=subprocess.run):
    """Path of the file `sim` loads for a simready uri; fetches and converts the asset first when needed.

    Raises RuntimeError when the importer fails or the asset does not convert for that simulator."""
    if sim not in SIMS:
        raise ValueError('unknown simulator %r' % sim)
    asset, revision = parse_uri(uri)
    root = cache_root(asset_root)
    path = sim_file(sim, asset, root)
    state = status(asset, sim, revision, root)
    if state is None or not path.exists():
        cmd = [python(), '-I', str(SCRIPT), asset, '--revision', revision, '--root', str(root)]
        proc = run(cmd, capture_output=True, text=True)
        if proc.returncode != 0:
            raise RuntimeError('import_simready.py %s failed (%s):\n%s' % (asset, ' '.join(cmd), proc.stderr[-2000:]))
        state = status(asset, sim, revision, root)
    if state != 'ok':
        raise RuntimeError('SimReady asset %s is not available in %s: %s' % (asset, sim, state))
    return path
