"""GPSR tasks: a RoboCup@Home command, the objects and people it needs, and the task (ADR 0003) that holds them.

  1. knowledge(base)     what the command generator may name, read from the world layout and the object catalogue:
                         rooms (the <room>#<furniture> prefixes), furniture, the furniture with a surface, objects
  2. generate_command()  a command from the RoboCup@Home CommandGenerator (github.com/RoboCupAtHome/CommandGenerator,
                         `pip install --no-deps git+https://github.com/RoboCupAtHome/CommandGenerator`), fed with 1
  3. build_prompt()      asks an LLM which objects and people have to exist when the task starts; parse_plan()
                         checks its JSON answer against 1
  4. plan_models()       places them (worldgen.placement, humans) as task models -> placement.task_text(): a task for
                         the base world, launched with world.launch.py world:=<base> task:=<task> in any simulator
                         (objects stand on their furniture, on_surface; people are static models at a world pose)

The LLM is any model behind one of two doors: an OpenAI-compatible HTTP endpoint (ask_http, here) or a
ChatLlmRecognition action server (scripts/generate_gpsr_task.py; no ROS in this module)."""

import json
import random
import re

from sobits_sim_worlds.worldgen import catalog, layout, placement, surfaces

NAMES = ['Adel', 'Angel', 'Axel', 'Charlie', 'Jane', 'Jules', 'Morgan', 'Paris', 'Robin', 'Simone']
PERSON_MODEL = 'model://owada_standing'
PERSON_WORDS = ('person', 'people', 'persons', 'man', 'woman', 'someone', 'them')
GENERATOR_HINT = ('the RoboCup@Home command generator is not installed: '
                  'pip install --no-deps git+https://github.com/RoboCupAtHome/CommandGenerator (or pass a command)')


def _words(name):
    return name.replace('_', ' ').replace('-', ' ').strip()


def object_label(model):
    """What a catalogue object is called in a command: ycb_013_apple -> apple, ycb_065-a_cups -> cups."""
    return _words(re.sub(r'^ycb_\d+(-[a-z])?_', '', model.split('://')[-1].split('/')[-1])).lower()


def knowledge(base):
    """What a command about the world `base` may name:
    {names, rooms {label: room}, locations {label: model name}, placement_locations {label: model name},
     objects {label: [uri]}, categories {category: [object label]}}."""
    lay = layout.load(base)
    furniture = [m for m in lay.static if surfaces.of(m['uri']) is not None and '#' in m['name']]
    rooms = {}
    for m in furniture:
        rooms.setdefault(_words(m['name'].split('#', 1)[0]), m['name'].split('#', 1)[0])
    short = [_words(m['name'].split('#', 1)[1]) for m in furniture]
    locations, placement_locations = {}, {}
    for m, label in zip(furniture, short):
        if not surfaces.of(m['uri']) and not re.search(r'table|shelf|desk|counter|sofa|bed|chair|sink|stand', label):
            continue  # people, plants: not a place a command names
        if short.count(label) > 1:  # two shelves: say which room
            label = '%s %s' % (_words(m['name'].split('#', 1)[0]), label)
        locations[label] = m['name']
        if surfaces.of(m['uri']):  # a bed or a chair too: objects: false only keeps random objects off it
            placement_locations[label] = m['name']
    objects, categories = {}, {}
    for model, e in sorted(catalog.load().items()):
        label = e.get('label') or object_label(model)
        objects.setdefault(label, []).append(catalog.uri_of(model))
        if label not in categories.setdefault(e['category'], []):
            categories[e['category']].append(label)
    return {'names': list(NAMES), 'rooms': rooms, 'locations': locations, 'placement_locations': placement_locations,
            'objects': objects, 'categories': categories}


def generate_command(know, category='', seed=None):
    """A GPSR command about the world: category '' (any), 'people' (no manipulation) or 'objects' (manipulation)."""
    try:
        from robocupathome_generator.gpsr_commands import CommandGenerator
        from robocupathome_generator.knowledge import Category, Knowledge
    except ImportError as exc:
        raise RuntimeError(GENERATOR_HINT) from exc
    k = Knowledge(names=know['names'], locations=list(know['locations']),
                  placement_locations=list(know['placement_locations']), rooms=list(know['rooms']),
                  objects_by_category={_words(c): list(o) for c, o in know['categories'].items()},
                  categories=[Category(singular=_words(catalog.CATEGORIES[c]), plural=_words(c))
                              for c in know['categories']],
                  storages={})
    state = random.getstate()  # the generator draws from the global random
    try:
        if seed is not None:
            random.seed(seed)
        command = CommandGenerator(k).generate_command_start(cmd_category=category)
    finally:
        random.setstate(state)
    return command[0].upper() + command[1:]


def build_prompt(command, know):
    example = {'object_spawns': [{'object_name': 'apple', 'target_location': 'tall table'}],
               'human_spawns': [{'target_room': 'living room', 'count': 1}]}
    return f"""You plan the start state of a simulated home for a RoboCup@Home GPSR task.
List only what has to exist when the task starts.

Task command:
{command}

Furniture an object can start on:
{json.dumps(sorted(know['placement_locations']), ensure_ascii=False)}

Rooms a person can start in:
{json.dumps(sorted(know['rooms']), ensure_ascii=False)}

Objects, by category:
{json.dumps(know['categories'], ensure_ascii=False)}

Rules:
- Answer with JSON only, no markdown, in exactly this schema: {json.dumps(example)}
- Use only names from the lists above. When the command names a category, pick one of its objects.
- An object the robot takes, finds, counts or describes starts where the command says it is; when the command does
  not say where, pick furniture in the room it names, else any.
- Do not add the furniture or the place an object is brought to.
- Every person the robot talks to, finds, meets, greets, guides, follows or counts starts in the room the command
  names (count = how many). The operator who gives the command is not listed.
- Nothing needed: empty lists."""


def ask_http(prompt, url, model, api_key='', timeout=120.0):
    """The answer of an OpenAI-compatible chat completions endpoint (.../v1/chat/completions: Groq, OpenAI, Ollama,
    llama.cpp, vLLM, ...) to a prompt."""
    import urllib.error
    import urllib.request
    body = json.dumps({'model': model, 'messages': [{'role': 'user', 'content': prompt}], 'temperature': 0}).encode()
    headers = {'Content-Type': 'application/json'}
    if api_key:
        headers['Authorization'] = 'Bearer ' + api_key
    try:
        with urllib.request.urlopen(urllib.request.Request(url, body, headers), timeout=timeout) as res:
            reply = json.loads(res.read().decode())
        return reply['choices'][0]['message']['content']
    except urllib.error.HTTPError as exc:
        raise RuntimeError('%s answered %s: %s' % (url, exc.code, exc.read().decode(errors='replace')[:300])) from exc
    except (urllib.error.URLError, KeyError, IndexError, ValueError) as exc:
        raise RuntimeError('no usable answer from %s: %s' % (url, exc)) from exc


def strip_json_fence(text):
    text = text.strip()
    if text.startswith('```'):
        text = '\n'.join(line for line in text.splitlines() if not line.startswith('```')).strip()
    return text


def _match(name, known, what):
    """The key of `known` a name of the LLM means (case, _ and the room prefix of furniture ignored)."""
    wanted = _words(str(name).split('#')[-1]).lower()
    for key in known:
        if wanted in (key.lower(), _words(key).lower()):
            return key
    for key in known:  # 'shelf' for 'study room shelf'
        if key.lower().endswith(' ' + wanted):
            return key
    raise RuntimeError('the plan names %s %r; the world has: %s' % (what, name, ', '.join(sorted(known))))


def parse_plan(text, know, command=''):
    """The LLM's answer as {object_spawns: [{object_name, target_location}], human_spawns: [{target_room, count}]}
    with every name one of knowledge(). A person the command clearly needs but the plan left out is added."""
    cleaned = strip_json_fence(text)
    try:
        raw = json.loads(cleaned)
    except json.JSONDecodeError as exc:
        raise RuntimeError('the plan is not JSON: %r' % cleaned[:300]) from exc
    plan = {'object_spawns': [], 'human_spawns': []}
    for e in raw.get('object_spawns') or []:
        plan['object_spawns'].append({
            'object_name': _match(e['object_name'], know['objects'], 'the object'),
            'target_location': _match(e['target_location'], know['placement_locations'], 'the location')})
    for e in raw.get('human_spawns') or []:
        plan['human_spawns'].append({'target_room': _match(e['target_room'], know['rooms'], 'the room'),
                                     'count': max(1, int(e.get('count', 1)))})
    have = {h['target_room'] for h in plan['human_spawns']}
    who = '|'.join(PERSON_WORDS + tuple(n.lower() for n in know['names']))
    for room in know['rooms']:  # "... Charlie in the study room", "a waving person in the bedroom"
        near = r'\b(?:%s)\b(?:\s+(?!then\b|and\b)\S+){0,6}?\s+in\s+the\s+%s\b' % (who, re.escape(room.lower()))
        if room not in have and re.search(near, command.lower()):
            plan['human_spawns'].append({'target_room': room, 'count': 1})
    return plan


def plan_models(plan, base, know, seed=None, person_model=PERSON_MODEL, world_sdf=None):
    """The models of a plan as task models (placement.task_text): objects as free bodies standing on a surface of
    their furniture ({name, uri, on_surface, pose} measured from the surface centre), people as static models at a
    world pose on free floor of their room ({name, uri, static: True, pose}; world_sdf: the composed base world,
    needed for people)."""
    rng = random.Random(seed)
    models = placement.world_models(base)  # furniture poses of the layout: the surfaces the frames are taken from
    specs, placed = [], {}
    for n, spawn in enumerate(plan['object_spawns'], start=1):
        name = know['placement_locations'][spawn['target_location']]
        areas = [placement.make_area(name, models[name]['uri'], models[name]['pose'], s, edge_margin=0.03)
                 for s, surface in surfaces.of(models[name]['uri']).items() if surface['z'] <= 1.5]
        uris = know['objects'][spawn['object_name']]
        fits = [a for a in areas if placement.eligible_uris(a, uris)]
        if not fits:
            raise RuntimeError('%s does not fit on %s' % (spawn['object_name'], spawn['target_location']))
        area = rng.choice(fits)
        uri = rng.choice(placement.eligible_uris(area, uris))
        radius = float(catalog.entry(uri).get('radius', 0.0))
        on = placed.setdefault(area['area_key'], [])
        x, y, z, yaw = placement.sample_pose_with_rng(area, on, rng, radius)
        on.append((x, y, radius))
        specs.append(placement.on_surface_entry({
            'name': 'gpsr_%s_%02d' % (spawn['object_name'].replace(' ', '_'), n), 'uri': uri, 'area': area,
            'pose': (x, y, z - float(catalog.entry(uri).get('bottom', 0.0)), yaw)}))
    people = 0
    for spawn in plan['human_spawns']:
        from sobits_sim_worlds.assets.layout import MODELS_DIR
        from sobits_sim_worlds.worldgen.humans import generate_human_spawn_poses_near_room
        if world_sdf is None:
            raise RuntimeError('the plan has people: plan_models needs world_sdf')
        poses = generate_human_spawn_poses_near_room(world_sdf, str(MODELS_DIR), know['rooms'][spawn['target_room']],
                                                     spawn['count'], '' if seed is None else '%s:%d' % (seed, people))
        for x, y, z, yaw in poses:
            people += 1
            specs.append({'name': 'gpsr_person_%02d' % people, 'uri': person_model, 'static': True,
                          'pose': {'x': x, 'y': y, 'z': z, 'yaw': yaw}})
    return specs
