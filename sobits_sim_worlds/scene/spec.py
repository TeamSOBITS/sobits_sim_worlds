"""Task spec (ADR 0003, "scene" in the code): one plain YAML file per task in config/tasks/ -- the objects an
experiment places and re-draws per reset in a world. One file is one task: a task that differs (other objects, other
poses, another world) is another file. No ROS imports.

  world: rcw2026_arena          # world layout the objects stand in
  models: {<name>: {pose: {x, y, z[, roll, pitch, yaw]}, randomize: {<field>: [lo, hi]}, radius: m, uri: ...,
                    on_surface: {model: <furniture of the world>, surface: <its surface, default top>}}}
                                # surface: [level1, level2, ...] -- one of them drawn per reset (the first at spawn)
                                # on_surface: pose and randomize are measured from the centre of that surface (x / y along
                                # the furniture's axes, z above the surface), so the object follows the furniture;
                                # without it the pose is a world pose
                                # radius is optional: left out, the uri's one in config/object_catalog.yaml, else 0
                                # static: true -- placed as a static model (a person of a GPSR task)
  pool: {<name>: {...}}         # candidates, same blocks as models
  pool_count: [lo, hi]          # drawn from pool per reset
  random: {count: 15, seed: 3, surfaces: [{model: <furniture>, surface: top}, ...]}
                                # random objects of config/object_catalog.yaml on furniture surfaces, drawn anew per
                                # reset and per launch (worldgen.placement: every key there; without surfaces, every
                                # surface of the world's furniture but seats, beds and the like)
  reference: {<name>: {pose: ...}}   # poses known but never placed (e.g. the robot, for a logger baseline)

  scene = load('rcjo2025_arena_objects')          # config/tasks/rcjo2025_arena_objects.yaml, or a path
  scene = load('sobits_vla_common/x')             # <ament share of sobits_vla_common>/config/tasks/x.yaml
  WorldResetter(scene.resetter_scene(), set_pose_fn); scene.uris(); scene.model_pose('sobit_home')

A file with the old presets: / active_preset: keys is refused (load raises ValueError): split it into one file per
task. A world layout (config/worlds) holds the furniture only; the objects are a task's, random ones included. A
model with a uri is spawned by the first reset, or right after the world starts when it is launched with
world_task:=<task> (world_task(), world_task.py). random_models() draws the random: block as task models standing on a surface
(on_surface); random_task() finds the task whose random: block a random world uses.

A model without x / y / z is skipped (warned), as world_reset_node did with the old parameter files.
"""
import logging
import os
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from sobits_sim_worlds.assets.layout import PKG
from sobits_sim_worlds.geometry import POSE_FIELDS, in_frame, yaw_of

BUILT_IN = Path('<built-in random task>')

TASKS_DIR = PKG / 'config' / 'tasks'

KEYS = ('world', 'models', 'pool', 'pool_count', 'random', 'reference')
REMOVED_KEYS = ('presets', 'active_preset')

_log = logging.getLogger(__name__)


@dataclass
class Scene:
    path: Path
    world: str = ''
    models: list = field(default_factory=list)     # resetter entries [{name, pose[, randomize, radius, uri, on, static]}]
    pool: list = field(default_factory=list)       # same entries, pool_count of them drawn per reset
    pool_count: list = None                        # [lo, hi], or None: the whole pool
    random: dict = None                            # the random: block ({} = every default surface), None: none
    reference: dict = field(default_factory=dict)  # name -> pose dict, never placed
    _layout: object = field(default=None, repr=False, compare=False)

    @property
    def name(self):
        return self.path.stem

    def resetter_scene(self):
        """The scene dict randomization.resetter.WorldResetter walks: {task, models, pool[, pool_count]}."""
        out = {'task': self.name, 'models': self.models, 'pool': self.pool}
        if self.pool_count:
            out['pool_count'] = list(self.pool_count)
        return out

    def uris(self):
        """name -> uri of every model with one."""
        return {e['name']: e['uri'] for e in self.models + self.pool if 'uri' in e}

    def layout(self):
        """The world layout of the task's world (loaded once)."""
        if self._layout is None:
            from sobits_sim_worlds.worldgen import layout
            if not self.world:
                raise KeyError('task %s names no world (needed for a model with on_surface:)' % self.name)
            self._layout = layout.load(self.world)
        return self._layout

    def frame(self, on, lay=None, live=None):
        """The frame {x, y, z, yaw} in the world of the surface a model stands on (on_surface: {model, surface}): the
        surface of config/model_surfaces.yaml at the furniture's pose -- live (x, y, z, qx, qy, qz, qw) when given,
        else its pose in lay (default: the task's world layout). The furniture is taken as upright."""
        from sobits_sim_worlds.worldgen import surfaces
        lay = lay or self.layout()
        model = next((m for m in lay.models if m['name'] == on['model']), None)
        if model is None:
            raise KeyError('world %s has no model %r' % (lay.name, on['model']))
        pose = _live_pose(live) or model['pose']
        return surfaces.frame(pose, surfaces.surface(model['uri'], on.get('surface') or None))

    def world_pose(self, entry, lay=None):
        """The nominal world pose dict of a model entry (its pose, through its on_surface when it has one)."""
        return in_frame(self.frame(entry['on'], lay), entry['pose']) if entry.get('on') else dict(entry['pose'])

    def world_name(self):
        """The task's world as a layout name (its file's stem when it is a layout file of a known folder)."""
        from sobits_sim_worlds.worldgen import layout
        try:
            path = layout.resolve(self.world)
        except FileNotFoundError:
            return self.world
        return path.stem if layout.exists(path.stem) and layout.resolve(path.stem) == path else self.world

    def raw_models(self):
        """The models block as the file writes it: [{name, uri, pose, ...}] ([] for the built-in defaults of
        random_task)."""
        if not self.path.is_file():
            return []
        block = (yaml.safe_load(self.path.read_text()) or {}).get('models') or {}
        return [dict(spec or {}, name=str(name)) for name, spec in block.items()]

    def random_models(self, lay=None, live_fn=None, count=None, seed=None, prefix=None, rng=None, names=None):
        """The random objects of the random: block, drawn now (worldgen.placement.expand): task model entries
        [{name, uri, on_surface: {model, surface}, pose: {x, y, z, yaw}}]; [] for a task without one. count / seed
        / prefix override the block's; without a seed (and rng) every call draws another set. The task's models
        are obstacles at their nominal world poses. live_fn(model) -> (x, y, z, qx, qy, qz, qw) of a furniture model
        in the simulator now, or None for its pose in lay (default: the task's world layout). names {uri: [entity
        names]} limits the draw to entities that exist (placement.place)."""
        from sobits_sim_worlds.worldgen import placement
        if self.random is None:
            return []
        block = dict(self.random) if isinstance(self.random, dict) else self.random
        for key, value in (('count', count), ('seed', seed), ('prefix', prefix)):
            if value is not None and isinstance(block, dict):
                block[key] = value
        lay = lay or self.layout()
        live_fn = live_fn or (lambda model: None)
        obstacles = []
        for e in self.models:
            try:
                p = in_frame(self.frame(e['on'], lay, live_fn(e['on']['model'])), e['pose']) if e.get('on') else e['pose']
            except KeyError:  # furniture the world does not have: that model is not placed either
                continue
            obstacles.append((p['x'], p['y'], p['z'], e.get('radius', 0.0)))
        return placement.expand(block, lay, rng, obstacles, lambda model: _live_pose(live_fn(model)), names)

    def random_entries(self, lay=None, live_fn=None, **kwargs):
        """random_models as resetter entries (as load() makes them from a file: radius from the catalogue)."""
        return _entries(self.name, {e['name']: e for e in self.random_models(lay, live_fn, **kwargs)})

    def model_pose(self, name):
        """Nominal world pose dict of a model (models, pool or reference), None when absent."""
        found = next((self.world_pose(e) for e in self.models + self.pool if e['name'] == name), None)
        return found if found is not None else self.reference.get(name)

    def layout_models(self, lay=None):
        """The models a world can include (a uri with a scheme: model://, primitive://, simready://, ...), as world
        layout models at their nominal poses (an on_surface is that of lay, default the task's world), free to move
        unless static: true. A random: block is drawn once (its seed, else anew) and its objects are added."""
        lay = lay or self.layout() if self.random is not None else lay
        entries = self.models + self.random_entries(lay)
        return [{'name': e['name'], 'uri': e['uri'], 'pose': self.world_pose(e, lay), 'static': bool(e.get('static'))}
                for e in entries if '://' in e.get('uri', '')]


def world_task(lay, task):
    """(models, replaced) of a task in a world layout: its models at their nominal poses (layout model dicts, a
    random: block drawn once) and the names of the world's furniture they replace. A world holds the furniture and a
    task the objects; a launch with world_task:= spawns them into the running world (world_task.py; a reset then
    moves them). A task model with the name of a piece of the world's furniture replaces it: this is how a task makes
    furniture movable (the bin a robot pushes) or puts it elsewhere, without another world."""
    added = load(task).layout_models(lay)
    furniture = {m['name'] for m in lay.models}
    return added, sorted(m['name'] for m in added if m['name'] in furniture)


def add_to_world(lay, task):
    """Add the objects of a task to a world layout (in memory): the world as world_task() makes it in a simulator.
    task is a task as load() takes it."""
    if not task:
        return lay
    added, _ = world_task(lay, task)
    mine = {m['name'] for m in added}
    lay.models = [m for m in lay.models if m['name'] not in mine] + added
    return lay


def tasks_of(world, tasks_dir=None):
    """The tasks of tasks_dir (default config/tasks) written for a world: what an export of the world also needs."""
    from sobits_sim_worlds.worldgen import layout
    want, out = layout.resolve(world), []
    for path in sorted(Path(tasks_dir or TASKS_DIR).glob('*.yaml')):
        scene = load(str(path))
        if scene.world and layout.exists(scene.world) and layout.resolve(scene.world) == want:
            out.append(scene)
    return out


def random_task(task='', world=''):
    """The task whose random: block makes the random objects of a world: task (a task with a random: block), else
    <world>_random of config/tasks when it exists, else the built-in defaults (random: {}: every default surface of
    the world's furniture, placement.default_surfaces). A world given with a task must be the task's."""
    from sobits_sim_worlds.worldgen import layout
    if not task and world and (TASKS_DIR / (layout.resolve(world).stem + '_random.yaml')).is_file():
        task = layout.resolve(world).stem + '_random'
    if not task:
        if not world:
            raise ValueError('random objects need a world or a task')
        layout.resolve(world)  # an unknown world fails here
        return Scene(BUILT_IN, str(world), random={})
    scene = load(task)
    if scene.random is None:
        raise ValueError('task %s has no random: block' % scene.name)
    if world and layout.resolve(world) != layout.resolve(scene.world):
        raise ValueError('task %s is for the world %s, not %s' % (scene.name, scene.world, world))
    return scene


def resolve(scene):
    """A task file path, a task name (config/tasks/<name>.yaml) or <package>/<name> (that ROS package's
    share/<package>/config/tasks/<name>.yaml) -> Path."""
    path = Path(os.path.expanduser(str(scene)))
    if path.suffix in ('.yaml', '.yml') and path.is_file():
        return path
    name = path.name[:-len('.yaml')] if path.name.endswith('.yaml') else path.name
    tasks_dir = TASKS_DIR
    parts = str(scene).split('/')
    if len(parts) == 2 and not path.is_absolute() and not str(scene).startswith(('.', '~')):
        from ament_index_python.packages import get_package_share_directory
        tasks_dir = Path(get_package_share_directory(parts[0])) / 'config' / 'tasks'
    found = tasks_dir / (name + '.yaml')
    if not found.is_file():
        raise FileNotFoundError('no task %r (not a file, not in %s)' % (str(scene), tasks_dir))
    return found


def load(scene):
    """A task file -> Scene. ValueError for a file in the old format (presets: / active_preset:)."""
    path = resolve(scene)
    doc = yaml.safe_load(path.read_text()) or {}
    if not isinstance(doc, dict):
        raise ValueError('task %s: not a mapping' % path)
    old = [k for k in REMOVED_KEYS if k in doc]
    if old:
        raise ValueError('task %s has %s: a task file is one task now (world, models, pool, pool_count, random, '
                         'reference at the top level); split it into one file per task, one for each preset'
                         % (path, ' and '.join(k + ':' for k in old)))
    for key in doc:
        if key not in KEYS:
            _log.warning('task %s: unknown key %r -- ignored', path.stem, key)
    name = path.stem
    random_block = None
    if 'random' in doc:  # checked when drawn (placement.random_problems) and by check_model_assets.py
        random_block = {} if doc['random'] is None else doc['random']
    return Scene(path, str(doc.get('world') or ''), _entries(name, doc.get('models')), _entries(name, doc.get('pool')),
                 list(doc['pool_count']) if doc.get('pool_count') else None, random_block,
                 {e['name']: e['pose'] for e in _entries(name, doc.get('reference'))})


def _live_pose(live):
    """A simulator pose (x, y, z, qx, qy, qz, qw) as a pose dict {x, y, z, yaw} (the model taken as upright); None
    stays None."""
    if live is None:
        return None
    return {'x': float(live[0]), 'y': float(live[1]), 'z': float(live[2]), 'yaw': yaw_of(live[3:7])}


def _radius(spec):
    """Clearance radius of a task model: the one written (0 = blocks nothing), else the measured one of its uri in
    config/object_catalog.yaml, else 0."""
    if spec.get('radius') is not None:
        return float(spec['radius'])
    if spec.get('uri'):
        from sobits_sim_worlds.worldgen import catalog
        return float(catalog.entry(str(spec['uri'])).get('radius', 0.0))
    return 0.0


def _entries(task, block):
    """{name: spec} -> resetter entries in file order (task: its name, for the warnings)."""
    entries = []
    for name, spec in (block or {}).items():
        spec = spec or {}
        pose = spec.get('pose') or {}
        missing = [k for k in POSE_FIELDS[:3] if k not in pose]
        if missing:
            _log.warning('task %r: model %r has no pose %s -- skipped', task, name, '/'.join(missing))
            continue
        entry = {'name': str(name), 'pose': {k: float(pose.get(k, 0.0)) for k in POSE_FIELDS}}
        randomize = {}
        for k, bounds in (spec.get('randomize') or {}).items():
            if k in POSE_FIELDS and len(bounds) == 2:
                randomize[k] = list(bounds)
            else:
                _log.warning('task %r: %r randomize.%s needs a pose field and 2 values -- ignored', task, name, k)
        if randomize:
            entry['randomize'] = randomize
        entry['radius'] = _radius(spec)
        if spec.get('uri'):
            entry['uri'] = str(spec['uri'])
        if spec.get('static'):
            entry['static'] = True
        if True in spec:  # YAML reads a bare `on:` key as the boolean true
            _log.warning('task %r: %r has a key `on:` (YAML reads it as true); write on_surface: -- skipped',
                         task, name)
            continue
        if spec.get('on_surface'):
            on = spec['on_surface'] if isinstance(spec['on_surface'], dict) else {'model': spec['on_surface']}
            if not on.get('model'):
                _log.warning('task %r: %r on_surface: needs a model (the furniture it stands on) -- skipped',
                             task, name)
                continue
            surface = on.get('surface') or ''
            if isinstance(surface, (list, tuple)):
                surfaces = [str(s) for s in surface if s]
                if not surfaces:
                    _log.warning('task %r: %r on_surface.surface is an empty list -- skipped', task, name)
                    continue
                entry['on'] = {'model': str(on['model']), 'surface': surfaces[0], 'surfaces': surfaces}
            else:
                entry['on'] = {'model': str(on['model']), 'surface': str(surface)}
        entries.append(entry)
    return entries
