"""scene.spec (ADR 0003): loading a scene file into WorldResetter's scene dict, uris, model poses.

  python3 -m pytest test/test_scene_spec.py
"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sobits_sim_worlds.scene import spec  # noqa: E402


def test_load(tmp_path):
    f = tmp_path / 'demo.yaml'
    f.write_text('''
world: arena
presets:
  default:
    models:
      robot: {pose: {x: 1, y: 2, z: 0, yaw: 1.5}}
      box: {uri: model://box, radius: 0.1, pose: {x: 0, y: 0, z: 0.4}, randomize: {x: [-1, 1], bad: [0, 1]}}
      no_pose: {pose: {x: 1}}
    pool: {cup: {uri: cups/cup.usda, pose: {x: 2, y: 0, z: 0}}}
    pool_count: [0, 1]
    reference: {logger_only: {pose: {x: 0, y: 0, z: 0.7}}}
''')
    scene = spec.load(f)
    assert spec.resolve(str(f)) == f and scene.world == 'arena' and scene.active_preset == ''
    d = scene.presets['default']
    assert [e['name'] for e in d['models']] == ['robot', 'box'] and d['pool_count'] == [0, 1]
    assert d['models'][0] == {'name': 'robot', 'radius': 0.0,
                              'pose': {'x': 1.0, 'y': 2.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 1.5}}
    assert d['models'][1]['randomize'] == {'x': [-1, 1]}
    assert scene.uris() == {'box': 'model://box', 'cup': 'cups/cup.usda'}
    assert scene.model_pose('default', 'cup')['x'] == 2.0 and scene.model_pose('default', 'logger_only')['z'] == 0.7
    assert scene.model_pose('default', 'nothing') is None
    with pytest.raises(FileNotFoundError):
        spec.resolve('no_such_scene')


class FakeClient:
    def __init__(self):
        self.calls, self.registered = [], {}

    def register(self, name, uri):
        self.registered[name] = uri

    def spawn(self, name, uri, pose):
        self.calls.append(('spawn', name, uri))
        return True

    def set_pose(self, name, pose):
        self.calls.append(('set_pose', name))
        return True

    def remove(self, name):
        self.calls.append(('remove', name))
        return True


class Node:
    def get_logger(self):
        return type('L', (), {'warning': lambda self, m: None})()


SCENE = """
active_preset: a
presets:
  a: {models: {robot: {pose: {x: 0, y: 0, z: 0}}, box: {uri: model://box, pose: {x: 1, y: 0, z: 0}}}}
  b: {models: {robot: {pose: {x: 2, y: 0, z: 0}}}}
"""


def test_scene_resetter(tmp_path):
    """A uri model is spawned once, then teleported; switching preset removes it, and the next use spawns again."""
    pytest.importorskip('simulation_interfaces')
    from sobits_sim_worlds.randomization.scene_reset import SceneResetter
    f = tmp_path / 's.yaml'
    f.write_text(SCENE)
    client = FakeClient()
    r = SceneResetter(Node(), 'gz', spec.load(f), client=client)
    assert client.registered == {'box': 'model://box'} and r.effective_preset() == 'a'
    assert r.reset().success and r.reset('a').success and r.reset('b').success and r.reset('a').success
    assert client.calls == [('set_pose', 'robot'), ('spawn', 'box', 'model://box'),
                            ('set_pose', 'robot'), ('set_pose', 'box'),
                            ('remove', 'box'), ('set_pose', 'robot'),
                            ('set_pose', 'robot'), ('spawn', 'box', 'model://box')]


def test_placement_areas_live_in_the_world_layouts():
    """worldgen placement areas are a key of the world layout (no separate file); a task file has none."""
    from sobits_sim_worlds.worldgen import layout, placement
    assert layout.load('rcjo2025_arena').placement_areas
    assert placement.placement_area_specs('pnp_challenge') == layout.load('pnp_challenge').placement_areas
    assert not (spec.TASKS_DIR / 'rcjo2025_arena.yaml').exists()


def test_a_task_model_without_a_radius_takes_the_catalogue_one():
    """radius is optional: written wins (0 = blocks nothing), else the measured one of the uri, else 0."""
    from sobits_sim_worlds.scene.spec import _entries
    from sobits_sim_worlds.worldgen import catalog
    pose = {'x': 0, 'y': 0, 'z': 0}
    got = {e['name']: e['radius'] for e in _entries('p', {
        'apple': {'uri': 'model://ycb_013_apple', 'pose': pose},
        'wide': {'uri': 'model://ycb_013_apple', 'radius': 0.2, 'pose': pose},
        'rug': {'uri': 'model://ycb_013_apple', 'radius': 0.0, 'pose': pose},
        'other': {'uri': 'toxsam://toxsam_jar', 'pose': pose},
        'placed': {'pose': pose}})}
    assert got == {'apple': catalog.entry('model://ycb_013_apple')['radius'], 'wide': 0.2, 'rug': 0.0,
                   'other': 0.0, 'placed': 0.0}
    assert got['apple'] > 0


def test_worlds_hold_furniture_and_tasks_the_objects():
    """No world layout places a catalogue object; a task adds its objects to a world for a launch."""
    from sobits_sim_worlds.worldgen import catalog, layout
    for name in layout.names():
        assert [m['name'] for m in layout.load(name).models if catalog.entry(m['uri'])] == [], name
    lay = spec.add_to_world(layout.load('precomp2025_arena'), 'precomp2025_arena_objects')
    mug = next(m for m in lay.models if m['name'] == 'mug')
    assert mug['uri'] == 'model://ycb_025_mug' and not mug['static'] and mug['pose']['z'] == 0.40
    assert '<name>mug</name>' in layout.compose_sdf(lay)
    n = len(layout.load('rcw2026_arena').models)
    with_can = spec.add_to_world(layout.load('rcw2026_arena'), 'sobit_home:can_on_table')
    assert [m['name'] for m in with_can.models[n:]] == ['tomato_soup_can']
    assert len(spec.add_to_world(with_can, 'sobit_home:can_on_table').models) == n + 1  # a name is added once
    with pytest.raises(KeyError, match='nope'):
        spec.add_to_world(layout.load('rcw2026_arena'), 'sobit_home:nope')
