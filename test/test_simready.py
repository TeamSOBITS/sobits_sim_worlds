"""SimReady assets on demand (ADR 0004): simready:// uris, the cache layout, ensure() and how the simulator profiles
and the MuJoCo pool resolve them. Standard library only; the builder (pxr) is exercised by scripts/import_simready.py.

  python3 -m pytest test/test_simready.py
"""
import json
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sobits_sim_worlds.importers import simready as S  # noqa: E402
from sobits_sim_worlds.mujoco import scene  # noqa: E402
from sobits_sim_worlds.sim_control import profiles  # noqa: E402

REV = 'a' * 40


def test_parse_uri():
    assert S.parse_uri('simready://dishware_mug_a01') == ('dishware_mug_a01', S.REVISION)
    assert S.parse_uri('simready://dishware_mug_a01/') == ('dishware_mug_a01', S.REVISION)
    assert S.parse_uri('simready://mug@' + REV) == ('mug', REV)
    for bad in ('model://mug', 'simready://', 'simready://../x', 'simready://mug@main', 'simready://a/b'):
        with pytest.raises(ValueError):
            S.parse_uri(bad)
    assert S.is_simready('simready://x') and not S.is_simready('model://x') and not S.is_simready(None)


def test_cache_layout(tmp_path, monkeypatch):
    monkeypatch.delenv('SOBITS_SIMREADY_ROOT', raising=False)
    assert S.cache_root(tmp_path) == tmp_path / 'simready'
    monkeypatch.setenv('SOBITS_SIMREADY_ROOT', str(tmp_path / 'c'))
    root = S.cache_root(tmp_path)
    assert root == tmp_path / 'c'
    assert S.source_dir('mug', REV, root) == root / '_src' / REV / 'mug'
    assert S.sim_file('isaac', 'mug', root) == root / 'mug' / 'mug.usda'
    assert S.sim_file('mujoco', 'mug', root) == root / 'mug' / 'mug.xml'
    assert S.sim_file('gz', 'mug', root) == root / 'mug' / 'model.sdf'


def fake_importer(root, status, calls):
    """A stand-in for scripts/import_simready.py: writes the files and simready.json it would."""
    def run(cmd, **_):
        calls.append(cmd)
        asset, rev = cmd[3], cmd[cmd.index('--revision') + 1]
        for sim in S.SIMS:
            S.sim_file(sim, asset, root).parent.mkdir(parents=True, exist_ok=True)
            S.sim_file(sim, asset, root).write_text(
                '#usda 1.0\n(\n customLayerData = {\n  string sobits_rigid_body = "asset/Geometry/obj"\n }\n)\n')
        (root / asset / S.INFO).write_text(json.dumps({'asset': asset, 'revision': rev, 'status': status}))
        return types.SimpleNamespace(returncode=0, stderr='')
    return run


def test_ensure_imports_once(tmp_path, monkeypatch):
    monkeypatch.delenv('SOBITS_SIMREADY_ROOT', raising=False)
    calls = []
    run = fake_importer(tmp_path / 'simready', {'isaac': 'ok', 'mujoco': 'ok', 'gz': 'failed: no mesh'}, calls)
    path = S.ensure('simready://mug', 'isaac', tmp_path, run=run)
    assert path == tmp_path / 'simready' / 'mug' / 'mug.usda' and len(calls) == 1
    assert calls[0][1:3] == ['-I', str(S.SCRIPT)] and calls[0][calls[0].index('--root') + 1] == str(path.parents[1])
    assert S.ensure('simready://mug', 'mujoco', tmp_path, run=run).name == 'mug.xml' and len(calls) == 1
    with pytest.raises(RuntimeError, match='not available in gz: failed: no mesh'):
        S.ensure('simready://mug', 'gz', tmp_path, run=run)
    S.ensure('simready://mug@' + REV, 'isaac', tmp_path, run=run)  # another revision imports again
    assert len(calls) == 2
    assert S.rigid_body(path) == 'asset/Geometry/obj' and S.rigid_body(tmp_path / 'missing.usda') is None


def test_ensure_reports_importer_failure(tmp_path):
    def run(cmd, **_):
        return types.SimpleNamespace(returncode=1, stderr='no package mug')
    with pytest.raises(RuntimeError, match='no package mug'):
        S.ensure('simready://mug', 'isaac', tmp_path, run=run)
    with pytest.raises(ValueError):
        S.ensure('simready://mug', 'webots', tmp_path, run=run)


def test_python_selection(monkeypatch):
    monkeypatch.setenv('SOBITS_SIMREADY_PYTHON', '~/venv/bin/python')
    assert S.python() == str(Path.home() / 'venv' / 'bin' / 'python')
    monkeypatch.delenv('SOBITS_SIMREADY_PYTHON')
    assert S.python() in (str(Path.home() / 'venvs' / 'simready' / 'bin' / 'python'), sys.executable)


def test_profiles_resolve_simready(tmp_path, monkeypatch):
    monkeypatch.delenv('SOBITS_SIMREADY_ROOT', raising=False)
    got = []

    def ensure(uri, sim, root):
        got.append((uri, sim, root))
        if sim == 'mujoco':  # an exported (static) model
            (tmp_path / 'mug.xml').write_text('<mujoco><worldbody><body name="link"><geom type="box" size="0.1 0.1 0.1"/></body></worldbody></mujoco>')
            return tmp_path / 'mug.xml'
        return tmp_path / sim
    monkeypatch.setattr(S, 'ensure', ensure)
    monkeypatch.setattr(S, 'rigid_body', lambda path: 'asset/Geometry/obj')
    uri = 'simready://mug'
    assert profiles.profile('isaac').resolve_uri(uri, tmp_path) == str(tmp_path / 'isaac')
    assert profiles.profile('gz').resolve_uri(uri, tmp_path) == str(tmp_path / 'gz')
    spawned = profiles.profile('mujoco').resolve_uri(uri, tmp_path)  # mujoco_sim_server spawns it free
    assert spawned == str(tmp_path / 'mujoco_spawn' / 'mug.xml') and '<freejoint' in Path(spawned).read_text()
    assert profiles.profile('isaac').moved_body(uri, tmp_path) == 'asset/Geometry/obj'
    assert profiles.profile('gz').moved_body(uri, tmp_path) is None
    assert got == [(uri, 'isaac', tmp_path), (uri, 'gz', tmp_path), (uri, 'mujoco', tmp_path),
                   (uri, 'isaac', tmp_path)]
    assert profiles.pool_model(uri) == 'mug' and profiles.pool_model('model://cup') == 'cup'
    assert profiles.pool_model('/abs/x.usda') is None


def test_mujoco_pool_simready(tmp_path, monkeypatch):
    models = tmp_path / 'mjcf' / 'models'
    monkeypatch.setattr(S, 'ensure', lambda uri, sim, root: Path(root) / 'simready' / sim / uri[len(S.SCHEME):])
    assert scene.model_file('simready://mug', str(models)) == str(tmp_path / 'simready' / 'mujoco' / 'mug')
    assert scene.model_file('cup', str(models)) == str(models / 'cup' / 'cup.xml')
    assert scene.parse_objects(['simready://mug a=simready://tray@' + REV, 'b=cup']) == {
        'mug': 'simready://mug', 'a': 'simready://tray@' + REV, 'b': 'cup'}
