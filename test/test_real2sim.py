"""real2sim:// models (importers.real2sim, importers.cache) and the one dispatch every path uses (importers)."""
import json
import types

import pytest

from sobits_sim_worlds import importers
from sobits_sim_worlds.importers import primitive, real2sim, simready, toxsam
from sobits_sim_worlds.worldgen import layout


@pytest.mark.parametrize('uri, module', [('simready://Bowl_A01', simready), ('toxsam://toxsam_book', toxsam),
                                         ('primitive://box_red', primitive), ('real2sim://cup', real2sim),
                                         ('model://ycb_024_bowl', None), ('_staging_bowl/bowl.usda', None)])
def test_one_dispatch_names_the_importer_of_a_uri(uri, module):
    assert importers.on_demand(uri) is module


def test_real2sim_knows_its_models_and_refuses_others():
    assert real2sim.parse_uri('real2sim://plate') == 'plate'
    with pytest.raises(KeyError, match='known: cup, plate, room'):
        real2sim.ensure('real2sim://bowl', 'mujoco', '/nowhere')


def _fake_build(root, status):
    calls = []

    def run(cmd, **kw):
        calls.append(cmd)
        name = cmd[3]
        d = root / 'real2sim' / name
        d.mkdir(parents=True, exist_ok=True)
        for f in ('model.sdf', name + '.xml', name + '.usda'):
            (d / f).write_text('x')
        want = real2sim.IMPORTER.recipe(real2sim.MODELS[name])
        (d / 'real2sim.json').write_text(json.dumps({'recipe': want, 'status': status}))
        return types.SimpleNamespace(returncode=0, stderr='')
    return run, calls


def test_real2sim_builds_once_and_returns_each_simulators_file(tmp_path, monkeypatch):
    monkeypatch.delenv('SOBITS_REAL2SIM_ROOT', raising=False)
    run, calls = _fake_build(tmp_path, {'gz': 'ok', 'isaac': 'ok', 'mujoco': 'ok'})
    files = {sim: real2sim.IMPORTER.ensure('real2sim://cup', sim, tmp_path, run=run) for sim in real2sim.SIMS}
    assert len(calls) == 1 and '--manifest' not in calls[0]  # recipes are in code
    assert files == {'gz': tmp_path / 'real2sim/cup/model.sdf', 'mujoco': tmp_path / 'real2sim/cup/cup.xml',
                     'isaac': tmp_path / 'real2sim/cup/cup.usda'}


def test_real2sim_reports_a_simulator_the_model_failed_in(tmp_path, monkeypatch):
    monkeypatch.delenv('SOBITS_REAL2SIM_ROOT', raising=False)
    run, _ = _fake_build(tmp_path, {'gz': 'ok', 'isaac': 'failed: no pxr', 'mujoco': 'ok'})
    with pytest.raises(RuntimeError, match='not available in isaac: failed: no pxr'):
        real2sim.IMPORTER.ensure('real2sim://plate', 'isaac', tmp_path, run=run)


def test_gazebo_layout_includes_a_built_model_folder(tmp_path, monkeypatch):
    monkeypatch.setattr(importers, 'ensure', lambda uri, sim, root=None: tmp_path / 'real2sim/room/model.sdf')
    xml = layout.include_xml({'name': 'room', 'uri': 'real2sim://room', 'static': True,
                              'pose': dict.fromkeys(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), 0.0)})
    assert '<uri>file://%s</uri>' % (tmp_path / 'real2sim/room') in xml
