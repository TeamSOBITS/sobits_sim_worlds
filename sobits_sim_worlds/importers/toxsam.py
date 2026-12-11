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
                                    spawned or composed like mjcf/models/<m>/<m>.xml)
  <name>/toxsam.json                recipe, provenance and per-simulator status

Building needs numpy, scipy, trimesh, coacd (and mujoco for the check), so ensure() runs scripts/import_toxsam.py in
$SOBITS_TOXSAM_PYTHON (default ~/venvs/simready/bin/python, else this Python) with $SDF2USD_BIN / $SDF2MJCF_BIN /
$USD_PATH from the environment. A model is rebuilt when its recipe in config/toxsam_assets.yaml or BUILDER changes.
"""
from pathlib import Path

from sobits_sim_worlds.importers.cache import PKG, SIMS, Importer  # noqa: F401  (SIMS: re-exported)

SCHEME = 'toxsam://'
MANIFEST = PKG / 'config' / 'toxsam_assets.yaml'
SCRIPT = PKG / 'scripts' / 'import_toxsam.py'
# Version of the files toxsam_build writes; a new one rebuilds every cached model on next use.
BUILDER = 2  # 2: plain mesh collisions with vertex normals (no optimization="convex_hull")
# Fields of an entry that decide the built files (a change rebuilds the model).
RECIPE = ('collection', 'asset', 'revision', 'height', 'length', 'scale', 'mass', 'static', 'force',
          'coacd_threshold', 'max_hulls')
IMPORTER = Importer(SCHEME, 'ToxSam', MANIFEST, SCRIPT, RECIPE, BUILDER, 'SOBITS_TOXSAM_ROOT', 'SOBITS_TOXSAM_PYTHON')
INFO = IMPORTER.info_file

is_toxsam = IMPORTER.is_uri
parse_uri = IMPORTER.parse_uri
recipe = IMPORTER.recipe
cache_root = IMPORTER.cache_root
model_dir = IMPORTER.model_dir
sim_file = IMPORTER.sim_file
info = IMPORTER.info
python = IMPORTER.python
status = IMPORTER.status


def entries(path=MANIFEST):
    """{name: entry} of config/toxsam_assets.yaml."""
    return IMPORTER.entries(path)


def entry(name, path=MANIFEST):
    return IMPORTER.entry(name, path)


def ensure(uri, sim, asset_root=None, run=None, manifest=MANIFEST):
    """Path of the file `sim` loads for a toxsam uri; builds the model first when needed (cache.Importer)."""
    import subprocess
    return IMPORTER.ensure(uri, sim, asset_root, run or subprocess.run, manifest)
