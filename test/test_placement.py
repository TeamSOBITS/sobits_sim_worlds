"""Random objects on furniture: the object catalogue, the furniture surfaces, the shared overlap rule and the random
world layouts (worldgen.placement)."""
import collections
import math
import random

import pytest

from sobits_sim_worlds.randomization import clearance
from sobits_sim_worlds.worldgen import catalog, layout, placement, surfaces

WORLDS = [n for n in layout.names() if layout.load(n).placement_areas]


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


@pytest.mark.parametrize('world', WORLDS)
def test_random_objects_stand_on_their_surface_clear_of_each_other(world):
    areas = {a['area_key']: a for a in placement.load_placement_areas(world, world)}
    for seed in range(5):
        specs = placement.generate_random_object_specs(world, world, 15, seed=seed)
        assert specs == placement.generate_random_object_specs(world, world, 15, seed=seed)
        assert [s['name'] for s in specs] == ['random_ycb_%02d' % i for i in range(1, 16)]
        on = collections.defaultdict(list)
        for s in specs:
            area, e = areas[s['area_key']], catalog.entry(s['uri'])
            r, (x, y, z, _yaw) = area['rect'], s['pose']
            u = math.cos(-r['yaw']) * (x - r['x']) - math.sin(-r['yaw']) * (y - r['y'])
            v = math.sin(-r['yaw']) * (x - r['x']) + math.cos(-r['yaw']) * (y - r['y'])
            assert abs(u) <= r['hx'] + 1e-9 and abs(v) <= r['hy'] + 1e-9
            assert z == pytest.approx(r['z'] + placement.DROP - e.get('bottom', 0.0)) and s['static'] is False
            assert not area['allowed_categories'] or e['category'] in area['allowed_categories']
            assert r['clearance'] is None or catalog.height(e) <= r['clearance']
            assert all(a <= b for a, b in zip(sorted(e['size'][:2]), sorted(r['size'])))  # it fits on the surface
            for px, py, pr in on[s['area_key']]:
                assert math.hypot(x - px, y - py) >= pr + e['radius'] + placement.GAP - 1e-9
            on[s['area_key']].append((x, y, e['radius']))


def test_a_full_area_hands_over_and_no_room_is_an_error():
    areas = placement.load_placement_areas('rcjo2025_arena', 'rcjo2025_arena')
    small = min(areas, key=lambda a: a['rect']['hx'] * a['rect']['hy'])
    specs = placement.generate_random_object_specs_from_data(
        12, [dict(small, selection_weight=1000.0), areas[0]], rng=random.Random(1))
    assert {s['area_key'] for s in specs} == {small['area_key'], areas[0]['area_key']}
    with pytest.raises(RuntimeError, match='No placement area has room'):
        placement.generate_random_object_specs_from_data(200, [small], rng=random.Random(1))
    capped = placement.generate_random_object_specs_from_data(
        3, [dict(small, max_objects=1), areas[0]], rng=random.Random(2))
    assert sum(s['area_key'] == small['area_key'] for s in capped) <= 1


def test_placement_area_keys_are_checked():
    assert placement.area_problems({'name': 'a', 'allowed_categories': ['food', 'fruits']}) == []
    assert 'min_object_spacing' in placement.area_problems({'name': 'a', 'min_object_spacing': 0.1})[0]
    assert 'kitchen_item' in placement.area_problems({'name': 'a', 'allowed_categories': ['kitchen_item']})[0]


def test_a_random_world_is_a_layout_that_extends_its_base(tmp_path):
    specs = placement.generate_random_object_specs('rcjo2025_arena', 'rcjo2025_arena', 4, seed=3)
    (tmp_path / 'random_arena.yaml').write_text(placement.layout_text('rcjo2025_arena', specs, 'seed 3'))
    lay, base = layout.load(str(tmp_path / 'random_arena.yaml')), layout.load('rcjo2025_arena')
    assert lay.base == 'rcjo2025_arena' and lay.placement_areas == base.placement_areas
    added = [m for m in lay.models if m['name'].startswith('random_ycb_')]
    assert len(added) == 4 and len(lay.models) == len(base.models) + 4 and not any(m['static'] for m in added)
    assert added[0]['pose']['x'] == pytest.approx(specs[0]['pose'][0], abs=1e-4)
    sdf = layout.compose_sdf(lay)
    assert sdf.count('<name>random_ycb_') == 4 and '<world name="rcjo2025_arena">' in sdf.replace("'", '"')
