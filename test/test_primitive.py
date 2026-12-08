"""primitive:// models: written from config/primitive_models.yaml on first use, never a model folder."""
import xml.etree.ElementTree as ET

import pytest

from sobits_sim_worlds.importers import primitive
from sobits_sim_worlds.sim_control import profiles
from sobits_sim_worlds.worldgen import layout, usd_world

RECIPE = {'shape': 'box', 'size': [0.075, 0.075, 0.075], 'mass': 0.3, 'color': [0.2, 0.4, 0.8, 1],
          'friction': 1.5, 'kp': 1e6, 'kd': 1.0}


def test_recipes_are_valid():
    for name, e in primitive.entries().items():
        assert primitive.recipe_problems(name, e) == [], name


def test_inertia_of_solid_shapes():
    assert primitive.inertia(RECIPE) == pytest.approx((2.8125e-4,) * 3)
    assert primitive.inertia({'shape': 'sphere', 'radius': 0.1, 'mass': 1})[0] == pytest.approx(0.004)
    assert primitive.inertia({'shape': 'cylinder', 'radius': 0.1, 'length': 0.2, 'mass': 1})[2] == pytest.approx(0.005)
    assert primitive.recipe_problems('x', {'shape': 'cone'})


def test_files_per_simulator(tmp_path, monkeypatch):
    monkeypatch.setattr(primitive, 'entry', lambda name, path=None: RECIPE)
    uri = 'primitive://box_to_pick'
    usd = primitive.ensure(uri, 'isaac', tmp_path)
    xml = primitive.ensure(uri, 'mujoco', tmp_path)
    sdf = primitive.ensure(uri, 'gz', tmp_path)
    assert usd.parent == xml.parent == sdf.parent == tmp_path / 'primitive' / 'box_to_pick'
    rigid, _, _, top = usd_world.physics_prims(str(usd))
    assert rigid == ['link'] and 'Looks' in top
    assert 'physics:staticFriction = 1.5' in usd.read_text()
    geom = ET.parse(xml).getroot().find('worldbody/body/geom')
    assert geom.get('type') == 'box' and geom.get('size') == '0.0375 0.0375 0.0375' and geom.get('friction')[:3] == '1.5'
    assert ET.parse(sdf).getroot().find('model/link/collision/surface/friction/ode/mu').text == '1.5'
    assert profiles.on_demand(uri) is primitive and profiles.pool_model(uri) == 'box_to_pick'


def test_world_embeds_the_model(monkeypatch):
    monkeypatch.setattr(primitive, 'entry', lambda name, path=None: RECIPE)
    m = {'name': 'cube', 'uri': 'primitive://box_to_pick', 'static': False,
         'pose': {'x': 2.0, 'y': -0.5, 'z': 0.45, 'roll': 0, 'pitch': 0, 'yaw': 0}}
    model = ET.fromstring(layout.include_xml(m))
    assert model.tag == 'model' and model.get('name') == 'cube'
    assert model.findtext('pose') == '2 -0.5 0.45 0 0 0' and model.findtext('static') == 'false'
