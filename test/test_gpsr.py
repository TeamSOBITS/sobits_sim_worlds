"""GPSR tasks (worldgen.gpsr): what a command may name, the LLM plan checked against it, and the task."""
import json

import pytest

from sobits_sim_worlds.geometry import in_frame
from sobits_sim_worlds.scene import spec
from sobits_sim_worlds.worldgen import catalog, gpsr, layout, placement

BASE = 'rcjo2025_arena'
COMMAND = 'Locate a kitchen item in the living room then take it and bring it to Charlie in the study room'


@pytest.fixture(scope='module')
def know():
    return gpsr.knowledge(BASE)


def test_knowledge_comes_from_the_layout_and_the_catalogue(know):
    assert set(know['rooms']) == {'living room', 'study room', 'dining room', 'bedroom'}
    assert know['rooms']['living room'] == 'living_room'
    assert know['locations']['long table'] == 'living_room#long_table'
    assert know['placement_locations']['bed'] == 'bedroom#bed'  # the mattress, found from the mesh
    assert set(know['placement_locations']) <= set(know['locations'])
    assert know['objects']['apple'] == ['model://ycb_013_apple'] and len(know['objects']['cups']) > 1
    assert set(know['categories']) == set(catalog.categories()) and 'apple' in know['categories']['fruits']
    assert gpsr.object_label('ycb_065-a_cups') == 'cups'


def test_generated_command_names_only_the_world(know):
    pytest.importorskip('robocupathome_generator')
    command = gpsr.generate_command(know, 'objects', seed=5)
    assert command == gpsr.generate_command(know, 'objects', seed=5) and command[0].isupper()


def test_generator_missing_says_how_to_install(know, monkeypatch):
    import sys
    monkeypatch.setitem(sys.modules, 'robocupathome_generator.gpsr_commands', None)
    with pytest.raises(RuntimeError, match='pip install'):
        gpsr.generate_command(know)


def test_plan_is_checked_against_the_world(know):
    answer = '```json\n%s\n```' % json.dumps({
        'object_spawns': [{'object_name': 'Mug', 'target_location': 'living_room#long_table'}], 'human_spawns': []})
    plan = gpsr.parse_plan(answer, know, COMMAND)
    assert plan['object_spawns'] == [{'object_name': 'mug', 'target_location': 'long table'}]
    assert plan['human_spawns'] == [{'target_room': 'study room', 'count': 1}]  # Charlie: added from the command
    assert gpsr.parse_plan('{}', know, 'Tell me how many foods there are on the shelf')['human_spawns'] == []
    with pytest.raises(RuntimeError, match="the object 'unicorn'"):
        gpsr.parse_plan('{"object_spawns": [{"object_name": "unicorn", "target_location": "shelf"}]}', know)
    with pytest.raises(RuntimeError, match='not JSON'):
        gpsr.parse_plan('sure! here is the plan', know)
    assert COMMAND in gpsr.build_prompt(COMMAND, know) and '"long table"' in gpsr.build_prompt(COMMAND, know)


def test_plan_becomes_a_task(know, tmp_path):
    plan = {'object_spawns': [{'object_name': 'mug', 'target_location': 'long table'},
                              {'object_name': 'apple', 'target_location': 'long table'}],
            'human_spawns': [{'target_room': 'study room', 'count': 1}]}
    sdf = tmp_path / 'base.sdf'
    sdf.write_text(layout.compose_sdf(layout.load(BASE)))
    models = gpsr.plan_models(plan, BASE, know, seed=1, world_sdf=str(sdf))
    assert models == gpsr.plan_models(plan, BASE, know, seed=1, world_sdf=str(sdf))
    assert [(m['name'], m.get('static', False)) for m in models] == [
        ('gpsr_mug_01', False), ('gpsr_apple_02', False), ('gpsr_person_01', True)]
    assert models[0]['uri'] == 'model://ycb_025_mug' and models[2]['uri'] == gpsr.PERSON_MODEL
    assert [m['on_surface'] for m in models[:2]] == [{'model': 'living_room#long_table', 'surface': 'top'}] * 2
    assert 'on_surface' not in models[2] and set(models[2]['pose']) == {'x', 'y', 'z', 'yaw'}
    assert all(abs(m['pose']['x']) < 0.6 and abs(m['pose']['y']) < 0.2 and m['pose']['z'] == pytest.approx(
        placement.DROP) for m in models[:2])  # on the 1.2 x 0.4 m table top, from its centre
    f = tmp_path / 'gpsr_x.yaml'
    f.write_text(placement.task_text(BASE, models, 'GPSR command: ' + COMMAND))
    task = spec.load(f)
    assert task.world == BASE and [e.get('static', False) for e in task.presets['default']['models']] == [
        False, False, True]
    lay = spec.add_to_world(layout.load(BASE), str(f))
    added = {m['name']: m for m in lay.models[-3:]}
    assert added['gpsr_person_01']['static'] and not added['gpsr_mug_01']['static']
    table = next(m for m in layout.load(BASE).models if m['name'] == 'living_room#long_table')
    assert abs(added['gpsr_mug_01']['pose']['x'] - table['pose']['x']) < 0.7
    assert added['gpsr_mug_01']['pose']['z'] == pytest.approx(0.4 + placement.DROP)
    assert '<name>gpsr_person_01</name>' in layout.compose_sdf(lay)
    with pytest.raises(RuntimeError, match='needs world_sdf'):
        gpsr.plan_models(plan, BASE, know, seed=1)


def test_a_command_may_put_objects_on_a_seat(know):
    """objects: false keeps random objects off a bed or a chair, not a GPSR command."""
    assert know['placement_locations']['bed'] == 'bedroom#bed' and 'arm chair' in know['placement_locations']
    models = gpsr.plan_models({'object_spawns': [{'object_name': 'apple', 'target_location': 'bed'}],
                               'human_spawns': []}, BASE, know, seed=2)
    assert models[0]['on_surface']['model'] == 'bedroom#bed'


def test_people_stand_inside_the_walls_of_the_shell(tmp_path):
    """The arena frame is written in the shell (no included frame model): its walls bound the floor."""
    from sobits_sim_worlds.assets.layout import MODELS_DIR
    from sobits_sim_worlds.worldgen import humans
    sdf = tmp_path / 'base.sdf'
    sdf.write_text(layout.compose_sdf(layout.load(BASE)))
    (x0, x1, y0, y1), obstacles = humans.build_obstacles_and_bounds(str(sdf), str(MODELS_DIR))
    assert 6.0 < x1 - x0 < 10.1 and 4.0 < y1 - y0 < 8.2 and len(humans.inline_model_rects(str(sdf))) > 4
    poses = humans.generate_human_spawn_poses(str(sdf), str(MODELS_DIR), 3, '7')
    assert len(poses) == 3 and poses == humans.generate_human_spawn_poses(str(sdf), str(MODELS_DIR), 3, '7')
    assert all(x0 <= x <= x1 and y0 <= y <= y1 and not humans.point_collides(x, y, obstacles, humans.HUMAN_RADIUS)
               for x, y, _z, _yaw in poses)


def test_any_openai_compatible_endpoint_can_plan(know):
    """The LLM is not tied to a provider: a chat completions endpoint is asked with the model named."""
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer
    seen = {}

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            seen['auth'] = self.headers.get('Authorization')
            seen['body'] = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            answer = json.dumps({'object_spawns': [{'object_name': 'apple', 'target_location': 'shelf'}]})
            reply = json.dumps({'choices': [{'message': {'content': answer}}]}).encode()
            self.send_response(200 if self.path.endswith('/chat/completions') else 404)
            self.end_headers()
            self.wfile.write(reply)

        def log_message(self, *args):
            pass

    server = HTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        base = 'http://127.0.0.1:%d' % server.server_port
        text = gpsr.ask_http(gpsr.build_prompt(COMMAND, know), base + '/v1/chat/completions', 'any-model', 'key')
        assert seen['body']['model'] == 'any-model' and COMMAND in seen['body']['messages'][0]['content']
        assert seen['auth'] == 'Bearer key'
        assert gpsr.parse_plan(text, know)['object_spawns'] == [{'object_name': 'apple', 'target_location': 'shelf'}]
        with pytest.raises(RuntimeError, match='404'):
            gpsr.ask_http('x', base + '/nope', 'm')
    finally:
        server.shutdown()
