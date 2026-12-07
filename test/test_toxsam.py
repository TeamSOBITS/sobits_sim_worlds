"""importers.toxsam: licence gate, size check, model frame, model.sdf and registry entry of a ToxSam import."""
import json
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from sobits_sim_worlds.assets import registry
from sobits_sim_worlds.importers import toxsam

PROJECT = {'id': 'pm-test', 'name': 'test', 'creator_id': 'Polygonal Mind', 'license': 'CC0',
           'asset_data_file': 'assets/pm-test.json'}
ASSET = {'id': 'test-001', 'name': 'Box_Thing', 'project_id': 'pm-test',
         'model_file_url': ('https://raw.githubusercontent.com/ToxSam/cc0-models-Polygonal-Mind/main/'
                            'projects/test/Box_Thing.glb'),
         'metadata': {'github_path': 'projects/test/Box_Thing.glb', 'file_size': None,
                      'attributes': [{'trait_type': 'Category', 'value': 'Tableware'},
                                     {'trait_type': 'Type', 'value': 'Mug'}]}}


def test_licence_gate():
    assert toxsam.licence({'license': 'CC0'}) == ('CC0-1.0', 'public')
    assert toxsam.licence({'license': 'CC-BY-4.0'}) == ('CC-BY-4.0', 'public')
    assert toxsam.licence({'license': 'CC-BY-NC-4.0'}) == ('CC-BY-NC-4.0', 'private')
    assert toxsam.licence({}) == ('unknown', 'private')


def test_size_check_and_scale():
    assert toxsam.size_problems([0.12, 0.1, 0.095], 'Mug') == []
    assert 'outside 0.06-0.20 m' in toxsam.size_problems([0.4, 0.3, 0.3], 'Mug')[0]
    assert toxsam.size_problems([2.0, 1.0, 1.0], 'NoSuchType') == []  # generic range
    v = np.array([[0, 0, 0], [0.3, 0.2, 0.4]])
    assert toxsam.scale_for(v, height=0.2) == pytest.approx(0.5)
    assert toxsam.scale_for(v, length=0.2) == pytest.approx(0.5)
    assert toxsam.scale_for(v, scale=2.0) == 2.0


def test_place_bottom_centre():
    v = np.array([[1.0, 2.0, 3.0], [3.0, 6.0, 5.0]])
    out, offset = toxsam.place(v, 0.5)
    np.testing.assert_allclose(out.min(0), [-0.5, -1.0, 0])
    np.testing.assert_allclose(out.max(0), [0.5, 1.0, 1.0])
    np.testing.assert_allclose(offset, [-1.0, -2.0, -1.5])


def test_y_up_to_z_up():
    np.testing.assert_allclose(toxsam.Y_UP_TO_Z_UP @ [0, 1, 0], [0, 0, 1])  # glTF up becomes z
    np.testing.assert_allclose(toxsam.Y_UP_TO_Z_UP @ [0, 0, 1], [0, -1, 0])


def test_model_sdf_and_registry_entry(tmp_path):
    from sobits_sim_worlds.assets import mass_properties as mp
    props = mp.MassProperties(0.3, [0, 0, 0.04], np.diag([1e-4, 1e-4, 2e-4]))
    text = toxsam.model_sdf('thing', 'thing.glb', 0.5, [0.1, -0.2, 0.3], ['thing_00.obj', 'thing_01.obj'], props)
    model = ET.fromstring(text.split('\n', 1)[1]).find('model')
    assert model.findtext('static') == 'false'
    link = model.find('link')
    assert float(link.findtext('inertial/mass')) == pytest.approx(0.3)
    cols = link.findall('collision')
    assert [c.find('geometry/mesh').get('optimization') for c in cols] == ['convex_hull'] * 2
    assert cols[1].findtext('geometry/mesh/uri') == 'model://thing/meshes/collision/thing_01.obj'
    visual = link.find('visual')
    assert visual.findtext('geometry/mesh/scale') == '0.5 0.5 0.5'
    pose = [float(x) for x in visual.findtext('pose').split()]
    np.testing.assert_allclose(pose, [0.1, -0.2, 0.3, np.pi / 2, 0, 0], atol=1e-5)
    static = ET.fromstring(toxsam.model_sdf('s', 's.glb', 1, [0, 0, 0], ['s_00.obj'], None, True).split('\n', 1)[1])
    assert static.findtext('model/static') == 'true' and static.find('model/link/inertial') is None

    entry = toxsam.registry_entry('thing', PROJECT, ASSET, 'CC0-1.0', 'public', 'changes: with colon', 'a "note"')
    data = yaml.safe_load(entry)['thing']
    assert data['source'] == 'toxsam' and data['confirmed'] is False and data['changes'] == 'changes: with colon'
    assert toxsam.FILES_REVISION in data['url'] and data['url'].endswith('projects/test/Box_Thing.glb')
    errors, pending = registry.problems({'thing': data}, ['thing'])
    assert errors == [] and len(pending) == 1  # unconfirmed until reviewed


def test_import_asset_end_to_end(tmp_path, monkeypatch):
    trimesh = pytest.importorskip('trimesh')
    pytest.importorskip('scipy')
    glb = tmp_path / 'src.glb'
    # a 1 m cube standing on y = 0 in glTF (Y-up), so z = 0 after the turn
    trimesh.creation.box([1.0, 1.0, 1.0]).apply_translation([0, 0.5, 0]).export(str(glb))
    monkeypatch.setattr(toxsam, 'find', lambda p, n, **kw: (PROJECT, ASSET))
    monkeypatch.setattr(toxsam, 'fetch_glb', lambda a, **kw: glb)
    monkeypatch.setattr(toxsam, 'convex_parts', lambda v, f, *a: (
        [(np.asarray(trimesh.Trimesh(v, f).convex_hull.vertices), np.asarray(trimesh.Trimesh(v, f).convex_hull.faces))],
        'convex hull'))
    manifest = tmp_path / 'model_assets.yaml'
    manifest.write_text('# header\n')
    models = tmp_path / 'models'
    with pytest.raises(SystemExit):  # no size given: the GLBs have game scale
        toxsam.import_asset('test', 'Box_Thing', 'thing', mass=0.3, models_dir=models, manifest=manifest,
                            log=lambda s: None)
    with pytest.raises(SystemExit):  # 1 m is no mug
        toxsam.import_asset('test', 'Box_Thing', 'thing', mass=0.3, scale=1.0, models_dir=models, manifest=manifest,
                            log=lambda s: None)
    report = toxsam.import_asset('test', 'Box_Thing', 'thing', mass=0.3, height=0.1, models_dir=models,
                                 manifest=manifest, log=lambda s: None)
    assert report['extent'] == [0.1, 0.1, 0.1] and report['visibility'] == 'public'
    out = models / 'thing'
    assert (out / 'meshes' / 'thing.glb').read_bytes() == glb.read_bytes()  # the GLB is kept as it is
    assert (out / 'meshes' / 'collision' / 'thing_00.obj').exists()
    inertia = report['inertia']
    np.testing.assert_allclose(inertia['com'], [0, 0, 0.05], atol=1e-6)
    np.testing.assert_allclose(inertia['inertia'][:3], [0.3 * 0.02 / 12] * 3, rtol=1e-4)
    entries = registry.load(manifest)
    assert entries['thing']['visibility'] == 'public' and entries['thing']['license'] == 'CC0-1.0'
    with pytest.raises(SystemExit):  # never overwrites
        toxsam.import_asset('test', 'Box_Thing', 'thing', mass=0.3, height=0.1, models_dir=models, manifest=manifest,
                            log=lambda s: None)
    json.dumps(report)


def test_index_pins():
    assert len(toxsam.INDEX_REVISION) == 40 and len(toxsam.FILES_REVISION) == 40
    assert toxsam.file_path({'model_file_url': 'https://raw.githubusercontent.com/x/y/main/projects/a/B.glb'}) == \
        'projects/a/B.glb'
