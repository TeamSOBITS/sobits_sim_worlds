"""Layout of export/ and of the Hugging Face dataset that mirrors it (standard library only).

One place for the paths the export, import, publish and download scripts agree on, so it works in the ROS
python, the IsaacLab venv and the sdf2mjcf venv alike. All paths are relative to the export root:

  sdf/<world>.sdf                     expanded world SDF
  usd/<world>.usda                    world USD; textures shared by all worlds in usd/materials/
  usd/models/<model>/<model>.usda     single-model USD
  usd/robots/<robot>/<robot>.usd      robot wrapper + its package dir (import_robot_assets.py)
  mjcf/<world>/<world>.xml            world MJCF with its assets/
  mjcf/models/<model>/<model>.xml     single-model MJCF
  mjcf/robots/<robot>/<robot>.xml     robot MJCF
  robots/<robot>.json                 robot provenance
  sdf|usd|mjcf/shells/...             world shells (shell_file; usd/shells/materials/ their textures, ADR 0006)
  layouts/<world>.yaml                world layout, extends resolved (the worlds are composed from these)
  MANIFEST.json, README.md            dataset manifest and card
  simready/                           local cache of SimReady assets (importers.simready), never published
  toxsam/                             local cache of ToxSam models (importers.toxsam), never published

The Gazebo models (models/<model>/: SDF, config, meshes, textures) are not in git either: they live under
models/<model>/ of the same dataset (public models) or of PRIVATE_REPO_ID (private ones), as
config/model_assets.yaml says, each repo with a models_attribution.md. git keeps models/README.md only.
"""
import fnmatch
import json
import subprocess
from pathlib import Path

PKG = Path(__file__).resolve().parents[2]  # the package root (config/, models/, export/)
EXPORT_DIR = PKG / 'export'
REPO_ID = 'team-sobits/sobits_sim_assets'
CONVERTED = ('usd', 'mjcf')
FORMATS = CONVERTED + ('sdf',)
MATERIALS = 'usd/materials'
MANIFEST = 'MANIFEST.json'
MODELS_DIR = PKG / 'models'
PRIVATE_REPO_ID = 'team-sobits/sobits_sim_assets_private'
MODEL_REPOS = {'public': REPO_ID, 'private': PRIVATE_REPO_ID}
MODEL_ATTRIBUTION = 'models_attribution.md'
# Worlds published only to the private dataset (closed variants included): publish_sim_assets.py --private-worlds.
# (rcw2026_data_collection is no longer a world, it was rcw2026_arena: the name stays here so that an old export of
# it is never taken for a public world.)
PRIVATE_WORLDS = ('rcjo2026_data_collection', 'rcw2026_data_collection')
# Worlds published to neither dataset: they place private models (the user, 2026-12-08).
UNPUBLISHED_WORLDS = ('rcw2026_hri', 'restaurant')
# World layouts in the export and the datasets, extends resolved (ADR 0006): layouts/<world>.yaml.
LAYOUTS = 'layouts'
# Local backups: never uploaded to either dataset.
BACKUPS = ('*.bak*', 'bak_*/*', '*/bak_*/*')
# SimReady cache (ADR 0004: fetched from nvidia/simready-assets on demand, never re-hosted): never uploaded.
SIMREADY = 'simready'
# ToxSam cache (ADR 0005: built from the pinned ToxSam GLBs on demand, never re-hosted): never uploaded.
TOXSAM = 'toxsam'
PRIMITIVE = 'primitive'  # <asset root>/primitive/: primitive:// models written on demand, never published
SPAWN = 'mujoco_spawn'  # <asset root>/mujoco_spawn/: models made spawnable in mujoco_sim_server, never published
SPAWN_USD = 'usd_spawn'  # <asset root>/usd_spawn/: models made static / free for an Isaac spawn, never published


def world_dir(fmt, world):
    """Directory a world's file of fmt is written to."""
    return {'usd': Path('usd'), 'mjcf': Path('mjcf') / world, 'sdf': Path('sdf')}[fmt]


def world_file(fmt, world):
    ext = {'usd': '.usda', 'mjcf': '.xml', 'sdf': '.sdf'}[fmt]
    return world_dir(fmt, world) / (world + ext)


def shell_dir(fmt, shell):
    """Directory a world shell's file of fmt is written to (ADR 0006; shell: name, + _closed for the closed one)."""
    return {'usd': Path('usd') / 'shells', 'mjcf': Path('mjcf') / 'shells' / shell, 'sdf': Path('sdf') / 'shells'}[fmt]


def shell_file(fmt, shell):
    ext = {'usd': '.usda', 'mjcf': '.xml', 'sdf': '.sdf'}[fmt]
    return shell_dir(fmt, shell) / (shell + ext)


def shell_patterns(fmt, shell):
    """Dataset patterns of one exported shell in fmt (USD textures: publish_sim_assets.usd_shell_textures)."""
    return {'usd': [shell_file('usd', shell).as_posix()], 'mjcf': ['%s/*' % shell_dir('mjcf', shell).as_posix()],
            'sdf': [shell_file('sdf', shell).as_posix()]}[fmt]


def layout_file(world):
    return Path(LAYOUTS) / (world + '.yaml')


def model_file(fmt, model):
    ext = {'usd': '.usda', 'mjcf': '.xml'}[fmt]
    return Path(fmt) / 'models' / model / (model + ext)


def robot_dir(fmt, robot):
    return Path(fmt) / 'robots' / robot


def robot_file(fmt, robot):
    """The robot's own file in its fmt dir (the entry point the simulators load)."""
    return robot_dir(fmt, robot) / (robot + {'usd': '.usd', 'mjcf': '.xml'}[fmt])


def robot_json(robot):
    return Path('robots') / ('%s.json' % robot)


def robot_patterns(robot, formats=CONVERTED, end_effectors=()):
    """Dataset patterns of one robot: its usd/mjcf dirs (per formats), its provenance json and the end effector /
    sensor module dirs (end_effectors/<name>/) its composed USDs reference."""
    return ['%s/*' % robot_dir(f, robot).as_posix() for f in CONVERTED if f in formats] \
        + [robot_json(robot).as_posix()] \
        + ['%s/end_effectors/%s/*' % (f, n) for f in CONVERTED if f in formats for n in end_effectors]


def robot_end_effectors(root, robot):
    """Module names in the robot's provenance json (import_robot_assets.py), [] without one."""
    p = Path(root) / robot_json(robot)
    return sorted(json.loads(p.read_text()).get('end_effectors') or {}) if p.is_file() else []


def world_patterns(fmt, world):
    """Dataset patterns of one world in fmt, including its closed variant."""
    return {'usd': ['usd/%s*' % world],
            'mjcf': ['mjcf/%s/*' % world, 'mjcf/%s_closed/*' % world],
            'sdf': ['sdf/%s*' % world]}[fmt]


def world_own_patterns(fmt, world):
    """Dataset patterns of exactly one world's files in fmt (no variants, no generated scene_*.xml)."""
    return {'usd': [world_file('usd', world).as_posix()],
            'mjcf': [world_file('mjcf', world).as_posix(), '%s/assets/*' % world_dir('mjcf', world).as_posix()],
            'sdf': [world_file('sdf', world).as_posix()]}[fmt]


def model_patterns(fmt, model):
    return ['%s/*' % model_file(fmt, model).parent.as_posix()] if fmt in CONVERTED else []


def git(repo, *cmd):
    """stdout of `git -C repo cmd...`, None if git or the repo is missing."""
    try:
        return subprocess.run(
            ['git', '-C', str(repo), *cmd], capture_output=True, text=True,
            check=True).stdout.strip()
    except (subprocess.CalledProcessError, OSError):
        return None


def is_backup(path):
    return any(fnmatch.fnmatch(path, pat) for pat in BACKUPS)


def model_files(models_dir=MODELS_DIR):
    """{model: [paths relative to models_dir]} of the files in the model folders (they live on Hugging Face), backups
    excluded."""
    out = {}
    for d in sorted(p for p in Path(models_dir).iterdir() if p.is_dir()) if Path(models_dir).is_dir() else []:
        files = sorted(f for f in (p.relative_to(models_dir).as_posix() for p in d.rglob('*')
                                   if p.is_file() and '__pycache__' not in p.parts)
                       if not is_backup(f))
        if files:
            out[d.name] = files
    return out
