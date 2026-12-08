"""Module layout of the sobits_sim_worlds Python package (ADR 0001): imports, path anchors, model:// resolution,
the model registry. No simulator needed; modules that need ROS messages or pxr are skipped when those are missing.

  python3 -m pytest test/test_package_layout.py
"""
import importlib
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sobits_sim_worlds.assets import fuel, layout, registry, sdf_models  # noqa: E402

PURE_MODULES = [
    'launch_utils',
    'sim_launch',
    'assets.layout',
    'assets.registry',
    'assets.sdf_models',
    'assets.fuel',
    'worldgen.placement',
    'worldgen.catalog',
    'worldgen.surfaces',
    'randomization.clearance',
    'worldgen.humans',
    'worldgen.layout',
    'worldgen.usd_world',
    'mujoco.scene',
    'mujoco.entities',
    'mujoco.plugins',
    'mujoco.world',
    'sim_control.profiles',
    'scene.spec',
    'randomization.resetter',
    'sim_control.gz_native',
    'importers.simready',
    'importers.toxsam',
]
OLD_MODULES = ['sim_assets', 'model_assets', 'fuel_models', 'generate_worlds', 'human_spawn_utils',
               'random_world_runtime_lib', 'gz_models', 'mujoco_scene', 'postprocess_usd']


@pytest.mark.parametrize('name', PURE_MODULES)
def test_module_imports(name):
    module = importlib.import_module('sobits_sim_worlds.' + name)
    assert Path(module.__file__).resolve().is_relative_to(ROOT / 'sobits_sim_worlds')


@pytest.mark.parametrize('name, needs', [
    ('sim_control.gz_cli', 'geometry_msgs'),
    ('sim_control.scene_client', 'simulation_interfaces'),
    ('randomization.scene_reset', 'simulation_interfaces'),
    ('mujoco.sim_server', 'mujoco_ros2_control_msgs'),
    ('worldgen.runtime', 'geometry_msgs'),
    ('export.usd_postprocess', 'pxr'),
])
def test_optional_module_imports(name, needs):
    pytest.importorskip(needs)
    importlib.import_module('sobits_sim_worlds.' + name)


@pytest.mark.parametrize('name', OLD_MODULES)
def test_old_module_names_are_gone(name):
    """D8: no compatibility re-exports."""
    assert not (ROOT / 'sobits_sim_worlds' / (name + '.py')).exists()


def test_pkg_anchor_is_the_package_root():
    assert layout.PKG == ROOT
    assert (layout.PKG / 'package.xml').is_file()
    assert layout.MODELS_DIR == ROOT / 'models'
    assert layout.EXPORT_DIR == ROOT / 'export'
    assert registry.MANIFEST == ROOT / 'config' / 'model_assets.yaml'
    assert registry.MANIFEST.is_file()


def test_layout_paths():
    """Paths inside export/ (and the HF dataset), relative to its root."""
    assert str(layout.world_file('mjcf', 'w')) == 'mjcf/w/w.xml'
    assert set(layout.MODEL_REPOS.values()) == {layout.REPO_ID, layout.PRIVATE_REPO_ID}


def _model(root, name, sdf='model.sdf', config=None):
    folder = root / name
    folder.mkdir(parents=True)
    (folder / sdf).write_text('<sdf version="1.10"><model name="%s"/></sdf>' % name)
    if config:
        (folder / 'model.config').write_text(config)
    return folder


def test_resolve_model_uri(tmp_path):
    first, second = tmp_path / 'a', tmp_path / 'b'
    _model(first, 'cup')
    _model(second, 'cup')
    _model(second, 'plate')
    assert sdf_models.resolve_uri('model://cup', roots=[first, second]) == first / 'cup' / 'model.sdf'
    assert sdf_models.resolve_uri('model://plate/', roots=[first, second]) == second / 'plate' / 'model.sdf'
    with pytest.raises(RuntimeError, match='No model SDF'):
        sdf_models.resolve_uri('model://missing', roots=[first])
    with pytest.raises(RuntimeError, match='Unsupported'):
        sdf_models.resolve_uri('file:///tmp/x', roots=[first])


def test_model_config_picks_newest_sdf(tmp_path):
    folder = _model(tmp_path, 'm', sdf='model-1_4.sdf', config=(
        '<model><sdf version="1.4">model-1_4.sdf</sdf><sdf version="1.10">model-1_10.sdf</sdf></model>'))
    (folder / 'model-1_10.sdf').write_text('<sdf version="1.10"/>')
    assert sdf_models.model_sdf(folder) == folder / 'model-1_10.sdf'


def test_fuel_uri_detection():
    assert fuel.is_fuel('https://fuel.gazebosim.org/1.0/OpenRobotics/models/Table')
    assert not fuel.is_fuel('model://table')


def test_world_includes(tmp_path):
    world = tmp_path / 'w.sdf'
    world.write_text('<sdf version="1.10"><world name="w">'
                     '<include><name>cup</name><uri>model://cup</uri><pose>1 2 3</pose><static>true</static></include>'
                     '</world></sdf>')
    [inc] = sdf_models.world_includes(world)
    assert (inc['name'], inc['uri'], inc['pose'], inc['static']) == ('cup', 'model://cup', [1, 2, 3, 0, 0, 0], True)


def test_registry_entries_are_valid():
    """Every entry of config/model_assets.yaml is complete (models need not be downloaded)."""
    entries = registry.load()
    assert entries
    errors, _ = registry.problems(entries, sorted(set(entries) - registry.package_models(entries)))
    assert errors == []


def test_registry_package_models():
    """source: package entries name their package and are not expected in models/."""
    entry = {'source': 'package', 'author': 'a', 'license': 'MIT-0', 'visibility': 'public', 'confirmed': True,
             'url': 'u', 'title': 't'}
    errors, pending = registry.problems({'p': dict(entry, package='pkg')}, [], publishable=True)
    assert errors == [] and pending == []
    errors, _ = registry.problems({'p': entry}, [])
    assert any('needs package' in e for e in errors)
    errors, _ = registry.problems({'p': dict(entry, package='pkg')}, ['p'])
    assert any('models/p exists' in e for e in errors)


def test_registry_flags_bad_entries():
    errors, _ = registry.problems({'x': {'source': 'web', 'visibility': 'public', 'license': 'unknown'}}, ['x'])
    text = '\n'.join(errors)
    for expected in ('missing author', 'needs url and title', 'public with an unknown licence'):
        assert expected in text


def test_model_files_skip_backups(tmp_path):
    _model(tmp_path, 'cup')
    (tmp_path / 'cup' / 'model.sdf.bak_old').write_text('x')
    (tmp_path / 'cup' / 'bak_1').mkdir()
    (tmp_path / 'cup' / 'bak_1' / 'model.sdf').write_text('x')
    assert layout.model_files(tmp_path) == {'cup': ['cup/model.sdf']}
    assert layout.is_backup('mjcf/robots/r/r.xml.bak_x') and not layout.is_backup('usd/robots/r/r.usd')


def test_simready_credits_cover_the_scenes():
    """Every simready:// uri in config/tasks/ is credited in config/simready_assets.yaml (CC-BY-4.0, ADR 0004)."""
    entries = registry.load(registry.SIMREADY_MANIFEST)
    uris = registry.scene_simready_uris()
    assert uris, 'no scene uses a SimReady asset (simready_demo.yaml should)'
    assert registry.simready_problems(entries, uris) == []


def test_simready_credit_problems():
    rev = 'b' * 40
    entries = {'mug': {'title': 'Mug', 'author': 'NVIDIA', 'license': 'CC-BY-4.0', 'revision': rev, 'url': 'u',
                       'simulators': ['isaac', 'webots']}}
    errors = registry.simready_problems(entries, {'simready://mug': ['a.yaml'], 'simready://cup': ['b.yaml'],
                                                  'simready://mug@' + 'c' * 40: ['c.yaml']})
    assert any('simulators must be' in e for e in errors)
    assert any('b.yaml: simready://cup has no entry' in e for e in errors)
    assert any(e.startswith('a.yaml:') and 'credits ' + rev in e for e in errors)  # default revision != rev
    assert any(e.startswith('c.yaml:') for e in errors)
