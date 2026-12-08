"""Random objects on furniture: the object catalogue, the furniture surfaces, the shared overlap rule and the random:
block of a task (worldgen.placement)."""
import collections
import math
import random

import pytest

import yaml

from sobits_sim_worlds.geometry import in_frame
from sobits_sim_worlds.randomization import clearance
from sobits_sim_worlds.scene import spec
from sobits_sim_worlds.worldgen import catalog, layout, placement, surfaces

RANDOM_TASKS = sorted(p.stem for p in spec.TASKS_DIR.glob('*.yaml')
                      if spec.load(p).random is not None)
SEATS = ['arm_chair', 'chair', 'chair_gray', 'rcw26_chair', 'aws_robomaker_residential_SofaB_01', 'rcw26_sofa',
         'sofa_leather', 'aws_robomaker_residential_Bed_01', 'rcw26_bed', 'trash_box']


def test_every_object_has_a_written_category_and_a_measured_radius():
    assert catalog.problems() == []
    entries = catalog.load()
    assert {catalog.uri_of(n) for n in entries} >= set(catalog.discover_ycb_uris())
    assert set(catalog.categories()) <= set(catalog.CATEGORIES)  # RoboCup@Home classes (and tools)
    assert set(catalog.categories()) >= {'fruits', 'snacks', 'food', 'dishes', 'cleaning_supplies', 'toys', 'tools'}
    assert catalog.entry('model://ycb_013_apple')['category'] == 'fruits'
    assert catalog.entry('model://ycb_048_hammer')['category'] == 'tools'  # not guessed from the name
    assert catalog.uris(['food']) and all(catalog.entry(u)['category'] == 'food' for u in catalog.uris(['food']))
    assert all(catalog.height(catalog.entry(u)) <= 0.1 for u in catalog.uris(max_height=0.1))


def test_the_catalogue_takes_any_object_uri(tmp_path):
    """A key is a model name or a full uri (fuel, primitive, simready, toxsam); a category has to be a known one."""
    f = tmp_path / 'catalog.yaml'
    f.write_text('folded_shirt_white: {category: fabrics, label: white shirt, radius: 0.18, size: [0.28, 0.22, 0.05]}\n'
                 '"primitive://box_to_pick": {category: toys, radius: 0.05, size: [0.075, 0.075, 0.075]}\n'
                 '"toxsam://toxsam_book": {category: books, radius: 0.1, size: [0.2, 0.15, 0.03]}\n')
    assert catalog.uris(['fabrics'], path=f) == ['model://folded_shirt_white']
    assert catalog.uris(['toys'], path=f) == ['primitive://box_to_pick']
    assert catalog.entry('primitive://box_to_pick', f)['radius'] == 0.05
    assert catalog.uri_of('ycb_013_apple') == 'model://ycb_013_apple' and catalog.name_of('toxsam://x') == 'toxsam://x'
    assert ["'books'" in text for _level, text in catalog.problems(f) if 'toxsam_book' in text] == [True]


def test_layout_furniture_is_listed_with_its_surfaces():
    assert placement.problems() == []
    assert set(surfaces.of('model://shelf')) == {'plate1', 'plate2', 'plate3', 'top'}
    assert surfaces.of('model://person_sitting') == {}            # listed: has none
    assert surfaces.of('model://no_such_model') is None            # not listed
    assert surfaces.surface('model://wrc_long_table')['size'] == [1.2, 0.4]
    assert surfaces.surface('fuel://OpenRobotics/Cafe table')['z'] == pytest.approx(0.775)  # no top: the highest
    with pytest.raises(KeyError, match='has no surface'):
        surfaces.surface('model://shelf', 'plate9')
    with pytest.raises(KeyError, match='no surface to place'):
        surfaces.surface('model://person_sitting')


def test_a_surface_turns_with_its_furniture():
    s = {'center': [0.1, 0.0], 'size': [1.2, 0.4], 'z': 0.4}
    r = surfaces.world_rect({'x': 2.0, 'y': 1.0, 'z': 0.0, 'yaw': math.pi / 2}, s, edge_margin=0.05)
    assert (r['x'], r['y'], r['z']) == pytest.approx((2.0, 1.1, 0.4))
    assert (r['hx'], r['hy']) == pytest.approx((0.55, 0.15))
    r = surfaces.world_rect([0, 0, 0, 0, 0, math.pi / 4], s)  # at 45 degrees the points stay on the surface
    rng = random.Random(0)
    for _ in range(200):
        x, y = surfaces.sample(r, rng)
        u = math.cos(-r['yaw']) * (x - r['x']) - math.sin(-r['yaw']) * (y - r['y'])
        v = math.sin(-r['yaw']) * (x - r['x']) + math.cos(-r['yaw']) * (y - r['y'])
        assert abs(u) <= 0.6 + 1e-9 and abs(v) <= 0.2 + 1e-9
    with pytest.raises(ValueError, match='leaves nothing'):
        surfaces.world_rect([0] * 6, s, edge_margin=0.2)


def test_overlap_rule():
    placed = [(0.0, 0.0, 0.05), (1.0, 0.0, 0.0)]
    assert not clearance.is_clear(0.09, 0.0, 0.05, placed)
    assert clearance.is_clear(0.11, 0.0, 0.05, placed)
    assert not clearance.is_clear(0.11, 0.0, 0.05, placed, gap=0.02)
    assert clearance.is_clear(1.0, 0.0, 0.05, placed)  # a placed radius of 0 blocks nothing
    draws = iter([(0.0, 0.0), (0.05, 0.0), (0.5, 0.0), (9.0, 9.0)])
    assert clearance.sample_clear(lambda: next(draws), lambda p: p, 0.05, placed, 5) == ((0.5, 0.0), 3)
    assert clearance.sample_clear(lambda: (0.0, 0.0), lambda p: p, 0.05, placed, 5) == ((0.0, 0.0), None)


def _check_on_surface(entries, lay, block):
    """Every object stands inside its surface (as placed), fits it, keeps clear of the others on it."""
    models = {m['name']: m for m in lay.models}
    on = collections.defaultdict(list)
    for e in entries:
        m, e_cat = models[e['on_surface']['model']], catalog.entry(e['uri'])
        s = surfaces.of(m['uri'])[e['on_surface']['surface']]
        frame = surfaces.frame(m['pose'], s)
        world = in_frame(frame, e['pose'])
        area = next(a for a in placement.random_areas(block, lay)
                    if a['area_key'] == '%s:%s' % (m['name'], e['on_surface']['surface']))
        assert abs(e['pose']['x']) <= area['rect']['hx'] + 1e-9 and abs(e['pose']['y']) <= area['rect']['hy'] + 1e-9
        assert e['pose']['z'] == pytest.approx(placement.DROP - e_cat.get('bottom', 0.0))
        assert not area['categories'] or e_cat['category'] in area['categories']
        assert s.get('clearance') is None or catalog.height(e_cat) <= s['clearance']
        assert all(a <= b for a, b in zip(sorted(e_cat['size'][:2]), sorted(s['size'])))  # it fits on the surface
        for px, py, pr in on[area['area_key']]:
            assert math.hypot(world['x'] - px, world['y'] - py) >= pr + e_cat['radius'] + area['gap'] - 1e-9
        on[area['area_key']].append((world['x'], world['y'], e_cat['radius']))


@pytest.mark.parametrize('task', RANDOM_TASKS)
def test_random_objects_stand_on_their_surface_clear_of_each_other(task):
    scene = spec.load(task)
    lay, block = scene.layout(), scene.random
    for seed in range(5):
        entries = scene.random_models(seed=seed)
        assert entries == scene.random_models(seed=seed)  # a seed: the same objects every time
        assert len(entries) == 15 and len({e['name'] for e in entries}) == 15
        assert all(e['name'] == placement.object_name('random', e['uri'], int(e['name'].rsplit('_', 1)[1])) for e in entries)  # a name says its model
        _check_on_surface(entries, lay, block)


def test_a_seed_in_the_block_gives_the_same_objects_and_none_another_set():
    lay = layout.load('rcjo2025_arena')
    block = {'count': [3, 6], 'seed': 7, 'prefix': 'obj'}
    first = placement.expand(block, lay)
    assert first == placement.expand(block, lay) and 3 <= len(first) <= 6 and all(e['name'] == placement.object_name('obj', e['uri'], int(e['name'].rsplit('_', 1)[1])) for e in first)
    unseeded = [placement.expand({'count': 4}, lay) for _ in range(3)]
    assert len({str(e) for e in unseeded}) == 3


def test_default_surfaces_leave_out_seats_and_high_ones():
    """Without a surface list: every surface of the world's furniture, but not of models marked objects: false nor
    above max_height; a task may still name a marked model (explicit opt-in)."""
    assert all(surfaces.load()[m].get('objects') is False for m in SEATS)
    assert surfaces.for_objects('model://shelf') and not surfaces.for_objects('model://arm_chair')
    lay = layout.load('rcjo2025_arena')
    uri = {m['name']: m['uri'] for m in lay.models}
    found = placement.default_surfaces(lay)
    assert ('living_room#long_table', 'top') in found and ('study_room#shelf', 'plate1') in found
    assert not [m for m, _ in found if surfaces.model_key(uri[m]) in SEATS]
    assert ('bedroom#arm_chair', 'top') not in found and not [m for m, _ in found if m == 'bedroom#bed']
    rcw = layout.load('rcw2026_arena')
    high = [(m['name'], s) for m in rcw.models for s, v in (surfaces.of(m['uri']) or {}).items()
            if surfaces.world_rect(m['pose'], v)['z'] > 1.6]
    assert high and not set(high) & set(placement.default_surfaces(rcw))
    assert set(high) <= set(placement.default_surfaces(rcw, max_height=3.0))
    chosen = placement.expand({'count': 3, 'seed': 1, 'surfaces': [{'model': 'bedroom#arm_chair'}]}, lay)
    assert {e['on_surface']['model'] for e in chosen} == {'bedroom#arm_chair'}
    assert {e['on_surface']['surface'] for e in chosen} == {'top'}  # the surface defaults to top


def test_a_full_area_hands_over_and_no_room_is_an_error():
    lay = layout.load('rcjo2025_arena')
    areas = placement.random_areas(yaml.safe_load(
        (spec.TASKS_DIR / 'rcjo2025_arena_random.yaml').read_text())['random'], lay)
    small = min(areas, key=lambda a: a['rect']['hx'] * a['rect']['hy'])
    specs = placement.place(12, [dict(small, weight=1000.0), areas[0]], random.Random(1))
    assert {s['area']['area_key'] for s in specs} == {small['area_key'], areas[0]['area_key']}
    with pytest.raises(RuntimeError, match='No surface has room'):
        placement.place(200, [small], random.Random(1))
    capped = placement.place(3, [dict(small, max_objects=1), areas[0]], random.Random(2))
    assert sum(s['area']['area_key'] == small['area_key'] for s in capped) <= 1


def test_fixed_models_are_obstacles():
    """The task's fixed models block the surface they stand on."""
    lay = layout.load('rcjo2025_arena')
    block = {'count': 4, 'seed': 2, 'surfaces': [{'model': 'living_room#long_table'}]}
    area = placement.random_areas(block, lay)[0]
    centre = (area['rect']['x'], area['rect']['y'], area['rect']['z'] + 0.05, 0.1)
    for e in placement.expand(block, lay, obstacles=[centre]):
        p = in_frame(area['frame'], e['pose'])
        assert math.hypot(p['x'] - centre[0], p['y'] - centre[1]) >= 0.1 + catalog.entry(e['uri'])['radius']


def test_random_blocks_are_checked():
    lay = layout.load('rcjo2025_arena')
    assert placement.random_problems({'count': 3, 'categories': ['food', 'fruits']}, lay) == []
    assert placement.random_problems({}, lay) == []
    texts = placement.random_problems({
        'count': -1, 'colour': 1, 'categories': ['kitchen_item'],
        'surfaces': [{'model': 'living_room#long_table', 'allowed_categories': ['food']}, {'model': 'nope'},
                     {'model': 'study_room#shelf', 'surface': 'plate9'},
                     {'model': 'living_room#tall_table', 'edge_margin': 0.3}]}, lay)
    want = ["unknown key 'colour'", 'count must be', "unknown category 'kitchen_item'", "unknown key 'allowed_categories'",
            "the world rcjo2025_arena has no model 'nope'", "has no surface 'plate9'", 'leaves nothing']
    assert all(any(w in t for t in texts) for w in want), texts
    with pytest.raises(ValueError, match="no model 'nope'"):
        placement.expand({'surfaces': [{'model': 'nope'}]}, lay)


def test_tasks_are_checked(tmp_path):
    assert placement.problems() == []
    f = tmp_path / 'bad.yaml'
    f.write_text("world: rcjo2025_arena\nrandom: {surfaces: [{model: sofa}]}\n"
                 "models: {a: {uri: model://ycb_013_apple, on_surface: {model: living_room#long_table, "
                 "surface: plate1}, pose: {x: 0, y: 0, z: 0}}}\n")
    texts = placement.task_problems(spec.load(f))
    assert len(texts) == 2 and "no model 'sofa'" in texts[0] and "no surface 'plate1'" in texts[1]
    old = tmp_path / 'old' / 'two.yaml'  # another package's task folder: a file with presets: is an error there too
    old.parent.mkdir()
    old.write_text("world: rcjo2025_arena\npresets:\n  a: {models: {}}\n  b: {models: {}}\n")
    found = placement.problems([old.parent])
    assert len(found) == 1 and found[0][0] == 'error' and 'split it into one file per task' in found[0][1]


def test_no_world_layout_has_placement_areas():
    """Where random objects go is a task's random: block; a layout that still has placement_areas is warned about."""
    for name in layout.names():
        assert 'placement_areas' not in (yaml.safe_load(layout.resolve(name).read_text()) or {}), name
    assert not hasattr(layout.Layout('x', None), 'placement_areas')


def test_a_layout_with_placement_areas_is_warned_and_ignored(tmp_path, monkeypatch):
    warned = []
    monkeypatch.setattr(layout._log, 'warning', lambda msg, *args: warned.append(msg % args))
    f = tmp_path / 'old.yaml'
    f.write_text('extends: rcjo2025_arena\nplacement_areas: [{name: living_room#long_table}]\n')
    lay = layout.load(str(f))
    assert len(lay.models) == len(layout.load('rcjo2025_arena').models)
    assert len(warned) == 1 and "a task's random: block" in warned[0]


def test_a_random_task_is_written_and_read_back(tmp_path):
    scene = spec.random_task('', 'rcjo2025_arena')
    assert scene.name == 'rcjo2025_arena_random'
    models = scene.random_models(count=4, seed=3)
    f = tmp_path / 'random_arena.yaml'
    f.write_text(placement.task_text(scene.world_name(), models, 'seed 3'))
    back = spec.load(f)
    assert back.world == 'rcjo2025_arena' and back.random is None
    assert [e['name'] for e in back.models] == [m['name'] for m in models]
    assert back.models[0]['on'] == models[0]['on_surface']
    assert back.models[0]['pose']['x'] == pytest.approx(models[0]['pose']['x'], abs=1e-4)
    lay = spec.add_to_world(layout.load('rcjo2025_arena'), str(f))
    assert sdf_count(layout.compose_sdf(lay)) == 4
    built_in = spec.random_task('', 'rcw2026_arena')  # no rcw2026_arena_random: every default surface
    assert built_in.path == spec.BUILT_IN and len(built_in.random_models(count=5, seed=1)) == 5
    with pytest.raises(ValueError, match='not rcw2026_arena'):
        spec.random_task('rcjo2025_arena_random', 'rcw2026_arena')
    with pytest.raises(ValueError, match='no random'):
        spec.random_task('rcjo2025_arena_objects')


def sdf_count(sdf):
    return sdf.count('<name>random_')


def test_a_draw_can_be_limited_to_the_objects_that_exist():
    """MuJoCo cannot add objects to a running scene: a draw then only places entities the scene has, each once."""
    lay = layout.load('rcjo2025_arena')
    have = ['random_ycb_013_apple_1', 'random_ycb_013_apple_2', 'random_ycb_025_mug_1', 'random_nothing_1', 'robot']
    names = placement.entity_uris(have)
    assert names == {'model://ycb_013_apple': have[:2], 'model://ycb_025_mug': have[2:3]}
    for seed in range(5):
        drawn = placement.expand({'count': 10, 'seed': seed}, lay, names=names)
        assert sorted(e['name'] for e in drawn) == sorted(have[:3])  # count capped at what exists
        assert all(e['uri'] == ('model://ycb_025_mug' if 'mug' in e['name'] else 'model://ycb_013_apple') for e in drawn)
    assert len(placement.expand({'count': 2, 'seed': 1}, lay, names=names)) == 2


def test_object_names_are_valid_everywhere_and_read_back():
    names = {placement.object_name('random', u, 1): u for u in catalog.uris()}
    assert len(names) == len(catalog.uris())  # no two models share a name
    assert all(n.replace('_', 'a').isalnum() for n in names)  # letters, digits and _ only (a USD prim name)
    assert placement.entity_uris(names) == {u: [n] for n, u in names.items()}
