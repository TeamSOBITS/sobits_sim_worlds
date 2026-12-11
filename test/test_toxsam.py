"""ToxSam models on demand (ADR 0005): toxsam:// uris, recipes, ensure(), the simulator profiles and the MuJoCo pool
(importers.toxsam); and the builder's licence, size check, model frame, model.sdf and build (importers.toxsam_build).
"""
import json
import types
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from sobits_sim_worlds.assets import registry
from sobits_sim_worlds.importers import toxsam
from sobits_sim_worlds.importers import toxsam_build as tb

PROJECT = {'id': 'pm-test', 'name': 'test', 'creator_id': 'Polygonal Mind', 'license': 'CC0',
           'asset_data_file': 'assets/pm-test.json'}
ASSET = {'id': 'test-001', 'name': 'Box_Thing', 'project_id': 'pm-test',
         'model_file_url': ('https://raw.githubusercontent.com/ToxSam/cc0-models-Polygonal-Mind/main/'
                            'projects/test/Box_Thing.glb'),
         'metadata': {'github_path': 'projects/test/Box_Thing.glb', 'file_size': None,
                      'attributes': [{'trait_type': 'Category', 'value': 'Tableware'},
                                     {'trait_type': 'Type', 'value': 'Mug'}]}}
ENTRY = {'collection': 'pm-test', 'asset': 'Box_Thing', 'revision': tb.FILES_REVISION, 'height': 0.1, 'mass': 0.3,
         'title': 'Box_Thing (test collection)', 'author': 'Polygonal Mind', 'license': 'CC0-1.0',
         'url': 'https://example.org/Box_Thing.glb', 'confirmed': True}


def write_manifest(path, entries):
    path.write_text(yaml.safe_dump(entries))
    return path


# ------------------------------------------------------------------------------------------------ uris, ensure

def test_parse_uri():
    assert toxsam.parse_uri('toxsam://toxsam_coffee_mug') == 'toxsam_coffee_mug'
    assert toxsam.parse_uri('toxsam://mug/') == 'mug'
    for bad in ('model://mug', 'toxsam://', 'toxsam://_files', 'toxsam://../x', 'toxsam://a/b', 'toxsam://Mug'):
        with pytest.raises(ValueError):
            toxsam.parse_uri(bad)
    assert toxsam.is_toxsam('toxsam://x') and not toxsam.is_toxsam('simready://x') and not toxsam.is_toxsam(None)


def test_cache_layout(tmp_path, monkeypatch):
    monkeypatch.delenv('SOBITS_TOXSAM_ROOT', raising=False)
    assert toxsam.cache_root(tmp_path) == tmp_path / 'toxsam'
    monkeypatch.setenv('SOBITS_TOXSAM_ROOT', str(tmp_path / 'c'))
    assert toxsam.cache_root(tmp_path) == tmp_path / 'c'
    root = tmp_path / 'c'
    assert toxsam.sim_file('isaac', 'mug', root) == root / 'mug' / 'mug.usda'
    assert toxsam.sim_file('mujoco', 'mug', root) == root / 'mug' / 'mug.xml'
    assert toxsam.sim_file('gz', 'mug', root) == root / 'mug' / 'model.sdf'


def fake_builder(root, manifest, status, calls):
    """A stand-in for scripts/import_toxsam.py: writes the files and toxsam.json it would."""
    def run(cmd, **kw):
        calls.append(cmd)
        name = cmd[cmd.index('--root') - 1]
        for sim in toxsam.SIMS:
            path = toxsam.sim_file(sim, name, root)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('x')
        data = {'name': name, 'recipe': toxsam.recipe(toxsam.entry(name, manifest)), 'status': status}
        (toxsam.model_dir(name, root) / toxsam.INFO).write_text(json.dumps(data))
        return types.SimpleNamespace(returncode=0, stderr='')
    return run


def test_ensure_builds_once_and_on_recipe_change(tmp_path, monkeypatch):
    monkeypatch.delenv('SOBITS_TOXSAM_ROOT', raising=False)
    manifest = write_manifest(tmp_path / 'toxsam_assets.yaml', {'mug': dict(ENTRY)})
    calls = []
    run = fake_builder(tmp_path / 'toxsam', manifest, {'isaac': 'ok', 'mujoco': 'ok', 'gz': 'failed: x'}, calls)
    path = toxsam.ensure('toxsam://mug', 'isaac', tmp_path, run=run, manifest=manifest)
    assert path == tmp_path / 'toxsam' / 'mug' / 'mug.usda' and len(calls) == 1
    assert '--manifest' in calls[0] and str(manifest) in calls[0]
    assert toxsam.ensure('toxsam://mug', 'mujoco', tmp_path, run=run, manifest=manifest).name == 'mug.xml'
    assert len(calls) == 1  # cached
    with pytest.raises(RuntimeError, match='not available in gz'):
        toxsam.ensure('toxsam://mug', 'gz', tmp_path, run=run, manifest=manifest)
    write_manifest(manifest, {'mug': dict(ENTRY, height=0.12)})  # a new recipe rebuilds
    toxsam.ensure('toxsam://mug', 'isaac', tmp_path, run=run, manifest=manifest)
    assert len(calls) == 2  # a failed status is reported, not rebuilt; the new recipe builds once more
    write_manifest(manifest, {'mug': dict(ENTRY, height=0.12, confirmed=False, note='x')})  # attribution only
    toxsam.ensure('toxsam://mug', 'isaac', tmp_path, run=run, manifest=manifest)
    assert len(calls) == 2
    with pytest.raises(KeyError):
        toxsam.ensure('toxsam://cup', 'isaac', tmp_path, run=run, manifest=manifest)
    with pytest.raises(ValueError):
        toxsam.ensure('toxsam://mug', 'webots', tmp_path, run=run, manifest=manifest)


def test_ensure_reports_a_failed_build(tmp_path, monkeypatch):
    monkeypatch.delenv('SOBITS_TOXSAM_ROOT', raising=False)
    manifest = write_manifest(tmp_path / 'm.yaml', {'mug': dict(ENTRY)})

    def run(cmd, **kw):
        return types.SimpleNamespace(returncode=1, stderr='error: no network')
    with pytest.raises(RuntimeError, match='no network'):
        toxsam.ensure('toxsam://mug', 'gz', tmp_path, run=run, manifest=manifest)


def test_profiles_and_mujoco_pool(tmp_path, monkeypatch):
    from sobits_sim_worlds.mujoco import scene
    from sobits_sim_worlds.sim_control import profiles
    monkeypatch.setattr(toxsam, 'ensure', lambda uri, sim, root: tmp_path / sim / toxsam.parse_uri(uri))
    uri = 'toxsam://mug'
    assert profiles.pool_model(uri) == 'mug' and profiles.on_demand(uri) is toxsam
    assert profiles.profile('gz').resolve_uri(uri, tmp_path) == str(tmp_path / 'gz' / 'mug')
    assert profiles.profile('isaac').resolve_uri(uri, tmp_path) == str(tmp_path / 'isaac' / 'mug')
    (tmp_path / 'mug.xml').write_text('<mujoco><worldbody><body name="link"><geom type="box" size="0.1 0.1 0.1"/></body></worldbody></mujoco>')
    monkeypatch.setattr(toxsam, 'ensure', lambda uri, sim, root: tmp_path / 'mug.xml')
    spawned = profiles.profile('mujoco').resolve_uri(uri, tmp_path)  # mujoco_sim_server spawns it free
    assert spawned == str(tmp_path / 'mujoco_spawn' / 'mug.xml') and '<freejoint' in open(spawned).read()
    models = tmp_path / 'mjcf' / 'models'
    monkeypatch.setattr(toxsam, 'ensure', lambda uri, sim, root: f'{root}/toxsam/{sim}')
    assert scene.model_file(uri, str(models)) == f'{tmp_path}/toxsam/mujoco'
    assert scene.parse_objects(['toxsam://mug a=toxsam://jar', 'b=cup']) == {
        'mug': 'toxsam://mug', 'a': 'toxsam://jar', 'b': 'cup'}


def test_registry_toxsam_problems():
    entries = {'mug': dict(ENTRY), 'jar': dict(ENTRY, confirmed=False, note='new'),
               'bad': {k: v for k, v in ENTRY.items() if k not in ('mass', 'height')}}
    errors, pending = registry.toxsam_problems(entries, {'toxsam://mug': ['a.yaml'], 'toxsam://cup': ['b.yaml'],
                                                         'toxsam://jar': ['c.yaml']})
    assert pending == ['toxsam jar: not confirmed (new)']
    assert any('b.yaml: toxsam://cup has no entry' in e for e in errors)
    assert any('c.yaml: toxsam://jar is not confirmed' in e for e in errors)
    assert any('toxsam bad: give exactly one of height' in e for e in errors)
    assert any('toxsam bad: a dynamic model needs mass' in e for e in errors)
    assert not any('mug' in e for e in errors)


def test_package_recipes_are_valid():
    entries = toxsam.entries()
    errors, pending = registry.toxsam_problems(entries, registry.scene_toxsam_uris())
    assert entries and errors == [] and pending == []
    assert all(tb.recipe_problems(e) == [] for e in entries.values())


# ------------------------------------------------------------------------------------------------------ builder

def test_licence():
    assert tb.licence({'license': 'CC0'}) == 'CC0-1.0'
    assert tb.licence({'license': 'CC-BY-4.0'}) == 'CC-BY-4.0'
    assert tb.licence({'license': 'CC-BY-NC-4.0'}) == 'CC-BY-NC-4.0'
    assert tb.licence({}) == 'unknown'


def test_size_check_and_scale():
    assert tb.size_problems([0.12, 0.1, 0.095], 'Mug') == []
    assert 'outside 0.06-0.20 m' in tb.size_problems([0.4, 0.3, 0.3], 'Mug')[0]
    assert tb.size_problems([2.0, 1.0, 1.0], 'NoSuchType') == []  # generic range
    v = np.array([[0, 0, 0], [0.3, 0.2, 0.4]])
    assert tb.scale_for(v, height=0.2) == pytest.approx(0.5)
    assert tb.scale_for(v, length=0.2) == pytest.approx(0.5)
    assert tb.scale_for(v, scale=2.0) == 2.0


def test_place_bottom_centre():
    v = np.array([[1.0, 2.0, 3.0], [3.0, 6.0, 5.0]])
    out, offset = tb.place(v, 0.5)
    np.testing.assert_allclose(out.min(0), [-0.5, -1.0, 0])
    np.testing.assert_allclose(out.max(0), [0.5, 1.0, 1.0])
    np.testing.assert_allclose(offset, [-1.0, -2.0, -1.5])


def test_y_up_to_z_up():
    np.testing.assert_allclose(tb.Y_UP_TO_Z_UP @ [0, 1, 0], [0, 0, 1])  # glTF up becomes z
    np.testing.assert_allclose(tb.Y_UP_TO_Z_UP @ [0, 0, 1], [0, -1, 0])


def test_model_sdf():
    from sobits_sim_worlds.assets import mass_properties as mp
    props = mp.MassProperties(0.3, [0, 0, 0.04], np.diag([1e-4, 1e-4, 2e-4]))
    text = tb.model_sdf('thing', 'thing.glb', 0.5, [0.1, -0.2, 0.3], ['thing_00.obj', 'thing_01.obj'], props)
    model = ET.fromstring(text.split('\n', 1)[1]).find('model')
    assert model.findtext('static') == 'false'
    link = model.find('link')
    assert float(link.findtext('inertial/mass')) == pytest.approx(0.3)
    cols = link.findall('collision')
    assert [c.find('geometry/mesh').get('optimization') for c in cols] == [None] * 2  # convex already
    assert cols[1].findtext('geometry/mesh/uri') == 'meshes/collision/thing_01.obj'  # relative: loads anywhere
    visual = link.find('visual')
    assert visual.findtext('geometry/mesh/uri') == 'meshes/thing.glb'
    assert visual.findtext('geometry/mesh/scale') == '0.5 0.5 0.5'
    pose = [float(x) for x in visual.findtext('pose').split()]
    np.testing.assert_allclose(pose, [0.1, -0.2, 0.3, np.pi / 2, 0, 0], atol=1e-5)
    static = ET.fromstring(tb.model_sdf('s', 's.glb', 1, [0, 0, 0], ['s_00.obj'], None, True).split('\n', 1)[1])
    assert static.findtext('model/static') == 'true' and static.find('model/link/inertial') is None


def test_write_obj_normals(tmp_path):
    """dartsim ignores a collision mesh without normals: every vertex gets one, pointing out of the hull."""
    v = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], float)
    f = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]])
    tb.write_obj(tmp_path / 'p.obj', v, f)
    lines = (tmp_path / 'p.obj').read_text().splitlines()
    normals = np.array([[float(x) for x in ln.split()[1:]] for ln in lines if ln.startswith('vn ')])
    assert len(normals) == 4 and [ln for ln in lines if ln.startswith('f ')][0] == 'f 1//1 3//3 2//2'
    np.testing.assert_allclose(np.linalg.norm(normals, axis=1), 1.0, atol=1e-5)  # printed with 6 decimals
    assert np.all(np.einsum('ij,ij->i', normals, v - v.mean(0)) > 0)  # outward


def test_recipe_problems():
    assert tb.recipe_problems(ENTRY) == []
    assert tb.recipe_problems(dict(ENTRY, length=0.2))[0].startswith('give exactly one')
    assert 'needs mass' in tb.recipe_problems({k: v for k, v in ENTRY.items() if k != 'mass'})[0]
    assert tb.recipe_problems({k: v for k, v in ENTRY.items() if k != 'mass'} | {'static': True}) == []


@pytest.fixture
def box_glb(tmp_path, monkeypatch):
    """A 1 m cube GLB standing on y = 0 (glTF Y-up) behind a fake index; convex_parts = its hull."""
    trimesh = pytest.importorskip('trimesh')
    pytest.importorskip('scipy')
    glb = tmp_path / 'src.glb'
    trimesh.creation.box([1.0, 1.0, 1.0]).apply_translation([0, 0.5, 0]).export(str(glb))
    monkeypatch.setattr(tb, 'find', lambda p, n, **kw: (PROJECT, ASSET))
    monkeypatch.setattr(tb, 'fetch_glb', lambda a, *args, **kw: glb)
    monkeypatch.setattr(tb, 'convex_parts', lambda v, f, *a: (
        [(np.asarray(trimesh.Trimesh(v, f).convex_hull.vertices), np.asarray(trimesh.Trimesh(v, f).convex_hull.faces))],
        'convex hull'))
    return glb


def test_new_entry(box_glb):
    with pytest.raises(SystemExit):  # no size given: the GLBs have game scale
        tb.new_entry('test', 'Box_Thing', 'thing', mass=0.3)
    with pytest.raises(SystemExit):  # 1 m is no mug
        tb.new_entry('test', 'Box_Thing', 'thing', scale=1.0, mass=0.3)
    text, report = tb.new_entry('test', 'Box_Thing', 'thing', height=0.1, mass=0.3)
    e = yaml.safe_load(text)['thing']
    assert report['extent'] == [0.1, 0.1, 0.1] and e['height'] == 0.1 and e['mass'] == 0.3
    assert e['confirmed'] is False and e['license'] == 'CC0-1.0' and tb.FILES_REVISION in e['url']
    assert tb.recipe_problems(e) == []
    errors, pending = registry.toxsam_problems({'thing': e}, {})
    assert errors == [] and len(pending) == 1  # unconfirmed until reviewed


def test_build(box_glb, tmp_path, monkeypatch):
    from sobits_sim_worlds.importers import sim_checks
    manifest = write_manifest(tmp_path / 'm.yaml', {'thing': dict(ENTRY)})
    monkeypatch.setattr(sim_checks, 'check_sdf', lambda p: 'ok')
    monkeypatch.setattr(sim_checks, 'check_mjcf', lambda p: 'ok')

    def fake_usd(out, name):
        raise RuntimeError('sdf2usd not found (set SDF2USD_BIN)')

    def fake_mjcf(out, name):
        (out / (name + '.xml')).write_text('<mujoco/>')
        return out / (name + '.xml')
    monkeypatch.setattr(tb, 'convert_usd', fake_usd)
    monkeypatch.setattr(tb, 'convert_mjcf', fake_mjcf)
    root = tmp_path / 'toxsam'
    data = tb.build('thing', root, manifest, log=lambda s: None)
    out = root / 'thing'
    assert data['status'] == {'gz': 'ok', 'mujoco': 'ok', 'isaac': 'failed: sdf2usd not found (set SDF2USD_BIN)'}
    assert (out / 'meshes' / 'thing.glb').read_bytes() == box_glb.read_bytes()  # the GLB is kept as it is
    assert (out / 'meshes' / 'collision' / 'thing_00.obj').exists() and (out / 'model.sdf').exists()
    assert data['extent'] == [0.1, 0.1, 0.1] and data['recipe'] == toxsam.recipe(ENTRY)
    assert data['recipe']['builder'] == toxsam.BUILDER
    np.testing.assert_allclose(data['inertia']['com'], [0, 0, 0.05], atol=1e-6)
    np.testing.assert_allclose(data['inertia']['inertia'][:3], [0.3 * 0.02 / 12] * 3, rtol=1e-4)
    assert toxsam.info('thing', root)['status']['gz'] == 'ok'
    assert toxsam.status('thing', 'gz', toxsam.recipe(ENTRY), root) == 'ok'
    write_manifest(manifest, {'thing': dict(ENTRY, height=1.0)})
    with pytest.raises(SystemExit, match='force: true overrides'):  # 1 m is no mug
        tb.build('thing', root, manifest, log=lambda s: None)
    write_manifest(manifest, {'thing': dict(ENTRY, height=1.0, force=True)})
    assert tb.build('thing', root, manifest, log=lambda s: None)['size_problems']


def test_index_pins():
    assert len(tb.INDEX_REVISION) == 40 and len(tb.FILES_REVISION) == 40
    assert tb.file_path({'model_file_url': 'https://raw.githubusercontent.com/x/y/main/projects/a/B.glb'}) == \
        'projects/a/B.glb'
