"""scene.spec (ADR 0003): loading a task file (one task per file) into WorldResetter's scene dict, uris, model poses.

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
models:
  robot: {pose: {x: 1, y: 2, z: 0, yaw: 1.5}}
  box: {uri: model://box, radius: 0.1, pose: {x: 0, y: 0, z: 0.4}, randomize: {x: [-1, 1], bad: [0, 1]}}
  no_pose: {pose: {x: 1}}
pool: {cup: {uri: cups/cup.usda, pose: {x: 2, y: 0, z: 0}}}
pool_count: [0, 1]
reference: {logger_only: {pose: {x: 0, y: 0, z: 0.7}}}
''')
    scene = spec.load(f)
    assert spec.resolve(str(f)) == f and scene.world == 'arena' and scene.name == 'demo' and scene.random is None
    assert [e['name'] for e in scene.models] == ['robot', 'box'] and scene.pool_count == [0, 1]
    assert scene.models[0] == {'name': 'robot', 'radius': 0.0,
                               'pose': {'x': 1.0, 'y': 2.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 1.5}}
    assert scene.models[1]['randomize'] == {'x': [-1, 1]}
    assert scene.resetter_scene() == {'task': 'demo', 'models': scene.models, 'pool': scene.pool,
                                      'pool_count': [0, 1]}
    assert scene.uris() == {'box': 'model://box', 'cup': 'cups/cup.usda'}
    assert scene.model_pose('cup')['x'] == 2.0 and scene.model_pose('logger_only')['z'] == 0.7
    assert scene.model_pose('nothing') is None
    with pytest.raises(FileNotFoundError):
        spec.resolve('no_such_scene')


@pytest.mark.parametrize('old', ['presets:\n  default:\n    models: {}\n', 'active_preset: a\nmodels: {}\n'])
def test_a_file_with_presets_is_refused(tmp_path, old):
    """One task per file: the old presets: / active_preset: format is an error that says how to fix it."""
    f = tmp_path / 'old.yaml'
    f.write_text('world: arena\n' + old)
    with pytest.raises(ValueError, match='split it into one file per task'):
        spec.load(f)


def test_every_task_loads():
    """config/tasks holds world-related tasks only, each one task (the VLA tasks are sobits_vla_common's)."""
    names = sorted(p.stem for p in spec.TASKS_DIR.glob('*.yaml'))
    assert names and all(n.endswith(('_objects', '_random')) or n in ('simready_demo', 'toxsam_demo') for n in names)
    for name in names:
        spec.load(name)


class FakeClient:
    def __init__(self):
        self.calls, self.registered, self.poses, self.static = [], {}, {}, set()

    def register(self, name, uri):
        self.registered[name] = uri

    def spawn(self, name, uri, pose, resource_string='', static=False):
        self.calls.append(('spawn', name, uri))
        self.poses[name] = (uri, pose)
        if static:
            self.static.add(name)
        return True

    def set_pose(self, name, pose):
        self.calls.append(('set_pose', name))
        self.poses[name] = (self.poses.get(name, (None,))[0], pose)
        return True

    def remove(self, name):
        self.calls.append(('remove', name))
        self.poses.pop(name, None)
        return True

    def entities(self):
        return list(self.poses)


class Node:
    def get_logger(self):
        return type('L', (), {'warning': lambda self, m: None})()


SCENE = """
models: {robot: {pose: {x: 0, y: 0, z: 0}}, box: {uri: model://box, pose: {x: 1, y: 0, z: 0}}}
"""


def test_scene_resetter(tmp_path):
    """A uri model is spawned once, then teleported; clear removes it (not the robot), and the next reset spawns it
    again."""
    pytest.importorskip('simulation_interfaces')
    from sobits_sim_worlds.randomization.scene_reset import SceneResetter
    f = tmp_path / 's.yaml'
    f.write_text(SCENE)
    client = FakeClient()
    r = SceneResetter(Node(), 'gz', spec.load(f), client=client)
    assert client.registered == {'box': 'model://box'}
    assert r.reset().success and r.reset().success
    cleared = r.clear()
    assert cleared.success and cleared.models_reset == ['box']
    assert r.reset().success
    assert client.calls == [('set_pose', 'robot'), ('spawn', 'box', 'model://box'),
                            ('set_pose', 'robot'), ('set_pose', 'box'),
                            ('remove', 'box'),
                            ('set_pose', 'robot'), ('spawn', 'box', 'model://box')]


def test_random_objects_are_a_tasks():
    """Where random objects go is a task's random: block (config/tasks/<world>_random.yaml), not the world's."""
    from sobits_sim_worlds.worldgen import layout
    scene = spec.load('rcjo2025_arena_random')
    assert scene.world == 'rcjo2025_arena' and scene.random['count'] == 15
    assert scene.uris() == {} and scene.model_pose('random_01') is None
    lay = spec.add_to_world(layout.load('rcjo2025_arena'), 'rcjo2025_arena_random')  # drawn once for a launch
    added = [m for m in lay.models if m['name'].startswith('random_')]
    assert len(added) == 15 and not any(m['static'] for m in added)
    assert all(m['pose']['z'] > 0.3 for m in added)  # on furniture, not on the floor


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
    n = len(layout.load('precomp2025_arena').models)
    assert len(spec.add_to_world(lay, 'precomp2025_arena_objects').models) == n + 6  # a name is added once
    with pytest.raises(FileNotFoundError, match='nope'):
        spec.add_to_world(layout.load('rcw2026_arena'), 'nope')


ON_TASK = '''
world: rcjo2026_arena
models:
  apple:
    uri: "model://ycb_013_apple"
    on_surface: {model: long_table, surface: top}
    pose: {x: 0.2, y: 0.1, z: 0.005}
    randomize: {x: [-0.05, 0.05]}
  free: {uri: "model://ycb_014_lemon", pose: {x: 1.0, y: 1.0, z: 0.0}}
'''


def test_a_model_on_a_surface_follows_its_furniture(tmp_path):
    """on_surface: {model, surface}: the pose is measured from the surface centre, wherever the furniture is."""
    import math
    import random
    from sobits_sim_worlds.geometry import quat_from_rpy
    from sobits_sim_worlds.randomization.resetter import WorldResetter
    from sobits_sim_worlds.worldgen import layout, surfaces
    f = tmp_path / 'on.yaml'
    f.write_text(ON_TASK)
    scene = spec.load(f)
    lay = layout.load('rcjo2026_arena')
    table = next(m for m in lay.models if m['name'] == 'long_table')
    top = surfaces.world_rect(table['pose'], surfaces.surface(table['uri'], 'top'))
    c, s = math.cos(table['pose'].get('yaw', 0.0)), math.sin(table['pose'].get('yaw', 0.0))

    # nominal: what a launch with task:= composes, and what model_pose reports
    apple = next(m for m in scene.layout_models() if m['name'] == 'apple')
    assert apple['pose']['x'] == pytest.approx(top['x'] + c * 0.2 - s * 0.1)
    assert apple['pose']['y'] == pytest.approx(top['y'] + s * 0.2 + c * 0.1)
    assert apple['pose']['z'] == pytest.approx(top['z'] + 0.005)
    assert scene.model_pose('apple') == apple['pose']
    assert scene.model_pose('free')['x'] == 1.0  # no on_surface: a world pose

    # a reset asks where the furniture is now: moved 1 m and turned a quarter, the apple goes with it
    live = (table['pose']['x'] + 1.0, table['pose']['y'], 0.0) + quat_from_rpy(0, 0, table['pose'].get('yaw', 0.0) + math.pi / 2)
    calls = {}
    random.seed(0)
    r = WorldResetter(scene.resetter_scene(), lambda n, *p: calls.setdefault(n, p) is not None,
                      frame_fn=lambda on: scene.frame(on, live=live))
    assert r.reset().success
    moved = scene.frame({'model': 'long_table', 'surface': 'top'}, live=live)
    x, y, z = calls['apple'][:3]
    lx = (x - moved['x']) * math.cos(moved['yaw']) + (y - moved['y']) * math.sin(moved['yaw'])
    ly = -(x - moved['x']) * math.sin(moved['yaw']) + (y - moved['y']) * math.cos(moved['yaw'])
    assert 0.15 <= lx <= 0.25 and ly == pytest.approx(0.1) and z == pytest.approx(top['z'] + 0.005)
    assert calls['free'][:2] == (1.0, 1.0)

    # furniture the world does not have: that model fails, the others are placed
    r = WorldResetter(scene.resetter_scene(), lambda n, *p: True, frame_fn=lambda on: scene.frame({'model': 'nope'}))
    result = r.reset()
    assert not result.success and 'apple' in result.message and result.models_reset == ['free']


RANDOM_SCENE = """
world: rcjo2025_arena
models: {robot: {pose: {x: 0, y: 0, z: 0}}}
random: {count: 4, surfaces: [{model: "living_room#long_table"}, {model: "dining_room#dining_table"}]}
"""
SEEDED_SCENE = """
world: rcjo2025_arena
random: {count: 3, seed: 5, prefix: seeded}
"""


def test_a_reset_draws_new_random_objects(tmp_path):
    """Each reset of a task with random: draws a new set (the same set with a seed); the previous random objects
    are removed when they are not drawn again, or respawned under another uri; clear removes them all."""
    pytest.importorskip('simulation_interfaces')
    from sobits_sim_worlds.randomization.scene_reset import SceneResetter
    f = tmp_path / 'r.yaml'
    f.write_text(RANDOM_SCENE)
    seeded_f = tmp_path / 'seeded.yaml'
    seeded_f.write_text(SEEDED_SCENE)
    client = FakeClient()
    r = SceneResetter(Node(), 'gz', spec.load(f), client=client)
    def objects(prefix='random'):
        return {n: p for n, p in client.poses.items() if n.startswith(prefix + '_')}

    client.poses['random_ycb_013_apple_9'] = ('model://ycb_013_apple', None)  # left by a launch with task:=
    result = r.reset()
    first = objects()
    assert result.success and result.models_placed == ['robot'] + list(first) and len(first) == 4
    assert ('remove', 'random_ycb_013_apple_9') in client.calls  # what was there and is not drawn goes
    assert [c for c in client.calls if c[0] == 'spawn'] == [('spawn', n, first[n][0]) for n in first]
    from sobits_sim_worlds.worldgen import placement
    assert placement.entity_uris(first) == {uri: [n] for n, (uri, _) in sorted(first.items())} or all(
        n in placement.entity_uris(first)[uri] for n, (uri, _) in first.items())  # a name says its model
    assert all(n.replace('_', 'a').isalnum() for n in first)  # a valid name in every simulator (USD prim)
    assert all(pose[2] > 0.3 for _, pose in first.values())  # on the tables, not on the floor

    client.calls.clear()
    assert r.reset().success
    second = objects()
    assert second != first and len(second) == 4  # a new set
    for n in set(first) | set(second):  # drawn again: moved; not drawn again: removed; new: spawned
        mine = [c for c in client.calls if c[1] == n]
        want = [('set_pose', n)] if n in first and n in second else (
            [('remove', n)] if n in first else [('spawn', n, second[n][0])])
        assert mine == want

    client.calls.clear()
    cleared = r.clear()  # the random objects go, the robot (no uri) stays
    assert cleared.success and sorted(cleared.models_reset) == sorted(second)
    assert sorted(client.calls) == sorted(('remove', n) for n in second) and objects() == {}
    client.calls.clear()
    assert r.reset().success and len(objects()) == 4  # and a reset draws again
    assert [c[0] for c in client.calls if c[1] != 'robot'] == ['spawn'] * 4

    client = FakeClient()
    r = SceneResetter(Node(), 'gz', spec.load(seeded_f), client=client)
    assert r.reset().success
    seeded = objects('seeded')
    assert len(seeded) == 3
    client.calls.clear()
    assert r.reset().success
    assert client.calls == [('set_pose', n) for n in seeded]  # the same set: only moved, to the same poses
    assert objects('seeded') == seeded

    # MuJoCo (mujoco_sim_server) spawns and deletes like Gazebo: a reset draws from the whole catalogue
    client = FakeClient()
    r = SceneResetter(Node(), 'mujoco', spec.load(f), client=client)
    assert r.reset().success
    drawn = [c for c in client.calls if c[0] == 'spawn']
    assert len(drawn) == 4


def test_a_static_model_is_spawned_static(tmp_path):
    pytest.importorskip('simulation_interfaces')
    pytest.importorskip('geometry_msgs')
    from sobits_sim_worlds.randomization.scene_reset import SceneResetter
    f = tmp_path / 's.yaml'
    f.write_text('models: {person: {uri: "model://person_sitting", static: true, pose: {x: 1, y: 0, z: 0}}}\n')
    scene = spec.load(f)
    assert scene.models[0]['static'] is True
    for sim in ('gz', 'mujoco', 'isaac'):  # the client makes it static its simulator's way
        client = FakeClient()
        assert SceneResetter(Node(), sim, scene, client=client).reset().success and client.static == {'person'}


def test_a_task_model_replaces_the_furniture_of_its_name(tmp_path):
    """A task that names a piece of the world's furniture replaces it: the bin becomes movable, with no other world."""
    f = tmp_path / 'bin.yaml'
    f.write_text('world: rcw2026_arena\nmodels:\n  kitchen_trashbin: {uri: "model://rcw26_trashbin", '
                 'pose: {x: -2.9, y: 0.3, z: 0.0}}\n')
    from sobits_sim_worlds.worldgen import layout
    base = layout.load("rcw2026_arena")
    was = next(m for m in base.models if m['name'] == 'kitchen_trashbin')
    lay = spec.add_to_world(layout.load('rcw2026_arena'), str(f))
    now = [m for m in lay.models if m['name'] == 'kitchen_trashbin']
    assert was['static'] and len(now) == 1 and not now[0]['static'] and now[0]['pose']['x'] == -2.9
    assert len(lay.models) == len(base.models)


def test_world_task_names_the_furniture_it_replaces(tmp_path):
    """world_task: the task's models at their nominal poses, and the furniture a model of the same name replaces."""
    from sobits_sim_worlds.worldgen import layout
    lay = layout.load('rcw2026_arena')
    furniture = lay.models[0]
    f = tmp_path / 't.yaml'
    f.write_text('world: rcw2026_arena\nmodels:\n  %s: {uri: "model://trash_box", pose: {x: 1, y: 2, z: 0}}\n'
                 '  extra_box: {uri: "model://trash_box", static: true, pose: {x: 0, y: 0, z: 0}}\n'
                 % furniture['name'])
    models, replaced = spec.world_task(lay, str(f))
    assert replaced == [furniture['name']]
    assert {m['name']: m['static'] for m in models} == {furniture['name']: False, 'extra_box': True}
    assert next(m for m in models if m['name'] == 'extra_box')['pose']['x'] == 0


SHELF_TASK = '''
world: rcw2026_arena
models:
  can:
    uri: "model://ycb_010_tomato_soup_can"
    on_surface: {model: bookshelf, surface: [level2, level4]}
    pose: {x: 0.0, y: 0.0, z: 0.0}
'''


def test_a_surface_list_draws_one_surface_per_reset(tmp_path):
    """on_surface.surface as a list: each reset stands the model on one of them (the first at spawn)."""
    import random
    from sobits_sim_worlds.randomization.resetter import WorldResetter
    from sobits_sim_worlds.worldgen import layout, surfaces
    f = tmp_path / 'shelf.yaml'
    f.write_text(SHELF_TASK)
    scene = spec.load(f)
    shelf = next(m for m in layout.load('rcw2026_arena').models if m['name'] == 'bookshelf')
    z = {s: surfaces.surface(shelf['uri'], s)['z'] for s in ('level2', 'level4')}
    assert scene.model_pose('can')['z'] == pytest.approx(z['level2'])
    seen = set()
    random.seed(1)
    for _ in range(20):
        calls = {}
        r = WorldResetter(scene.resetter_scene(), lambda n, *p: calls.setdefault(n, p) is not None,
                          frame_fn=lambda on: scene.frame(on))
        assert r.reset().success
        seen.add(round(calls['can'][2], 4))
    assert seen == {round(v, 4) for v in z.values()}
