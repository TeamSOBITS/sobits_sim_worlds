"""Task spec (ADR 0003, "scene" in the code): one plain YAML file per task in config/tasks/ -- the objects an
experiment places and re-draws per reset in a world. No ROS imports.

  world: rcw2026_arena          # Gazebo world name
  active_preset: pickup_block   # preset of a reset that names none (else 'default')
  presets:
    <preset>:
      models: {<name>: {pose: {x, y, z[, roll, pitch, yaw]}, randomize: {<field>: [lo, hi]}, radius: m, uri: ...,
                        on_surface: {model: <furniture of the world>, surface: <its surface, default top>}}}
                                # on_surface: pose and randomize are measured from the centre of that surface (x / y along
                                # the furniture's axes, z above the surface), so the object follows the furniture;
                                # without it the pose is a world pose
                                # radius is optional: left out, the uri's one in config/object_catalog.yaml, else 0
      pool: {<name>: {...}}     # candidates, same blocks as models
      pool_count: [lo, hi]      # drawn from pool per reset
      reference: {<name>: {pose: ...}}   # poses known but never placed (e.g. the robot, for a logger baseline)

  scene = load('sobit_home')            # config/tasks/sobit_home.yaml, or a path
  scene = load('sobits_vla_common/x')   # <ament share of sobits_vla_common>/config/tasks/x.yaml (another package's tasks)
  WorldResetter(scene.resetter_scene(), set_pose_fn); scene.uris(); scene.model_pose('can_on_shelf', 'sobit_home')

A world layout (config/worlds) holds the furniture only; the objects are a task's. A model with a uri is spawned by
the first reset, or is there from the start when the world is launched with task:=<task>[:<preset>] (add_to_world).

A model without x / y / z is skipped (warned), as world_reset_node did with the old parameter files.
"""
import logging
import os
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from sobits_sim_worlds.assets.layout import PKG
from sobits_sim_worlds.geometry import POSE_FIELDS, in_frame, yaw_of

TASKS_DIR = PKG / 'config' / 'tasks'

_log = logging.getLogger(__name__)


@dataclass
class Scene:
    path: Path
    world: str = ''
    active_preset: str = ''
    presets: dict = field(default_factory=dict)   # name -> {'models': [entry], 'pool': [entry][, 'pool_count']}
    reference: dict = field(default_factory=dict)  # preset -> {name: pose dict}, never placed
    _layout: object = field(default=None, repr=False, compare=False)

    def resetter_scene(self):
        """The scene dict randomization.resetter.WorldResetter walks."""
        return {'presets': self.presets, 'active_preset': self.active_preset}

    def uris(self):
        """name -> uri of every model with one (the first uri wins when presets disagree)."""
        out = {}
        for data in self.presets.values():
            for e in data['models'] + data['pool']:
                if 'uri' in e:
                    if out.setdefault(e['name'], e['uri']) != e['uri']:
                        _log.warning('model %r has two uris; keeping %r', e['name'], out[e['name']])
        return out

    def layout(self):
        """The world layout of the task's world (loaded once)."""
        if self._layout is None:
            from sobits_sim_worlds.worldgen import layout
            if not self.world:
                raise KeyError('task %s names no world (needed for a model with on_surface:)' % self.path.stem)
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
        pose = model['pose']
        if live is not None:
            pose = {'x': live[0], 'y': live[1], 'z': live[2], 'yaw': yaw_of(live[3:7])}
        rect = surfaces.world_rect(pose, surfaces.surface(model['uri'], on.get('surface') or None))
        return {'x': rect['x'], 'y': rect['y'], 'z': rect['z'], 'yaw': float(pose.get('yaw', 0.0))}

    def world_pose(self, entry, lay=None):
        """The nominal world pose dict of a model entry (its pose, through its on_surface when it has one)."""
        return in_frame(self.frame(entry['on'], lay), entry['pose']) if entry.get('on') else dict(entry['pose'])

    def model_pose(self, preset, name):
        """Nominal world pose dict of a model (models, pool or reference) in a preset, None when absent."""
        data = self.presets.get(preset) or {}
        found = next((self.world_pose(e) for e in data.get('models', []) + data.get('pool', [])
                      if e['name'] == name), None)
        return found if found is not None else (self.reference.get(preset) or {}).get(name)


    def layout_models(self, preset='', lay=None):
        """The models of a preset ('' = active_preset, else 'default') a world can include (a uri with a scheme:
        model://, primitive://, simready://, ...), as world layout models at their nominal poses (an on_surface is that of
        lay, default the task's world), free to move."""
        preset = preset or self.active_preset or 'default'
        if preset not in self.presets:
            raise KeyError('task %s has no preset %r (it has: %s)' % (self.path.stem, preset, ', '.join(self.presets)))
        return [{'name': e['name'], 'uri': e['uri'], 'pose': self.world_pose(e, lay), 'static': False}
                for e in self.presets[preset]['models'] if '://' in e.get('uri', '')]


def add_to_world(lay, task):
    """Add the objects of a task to a world layout (in memory): task is <task>[:<preset>], a task as load() takes
    it. A world holds the furniture and a task the objects; a launch with task:= starts with both, the objects at
    their nominal poses (a reset then moves them). A name the world already has stays the world's."""
    if not task:
        return lay
    name, _, preset = str(task).partition(':')
    have = {m['name'] for m in lay.models}
    lay.models = lay.models + [m for m in load(name).layout_models(preset, lay) if m['name'] not in have]
    return lay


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
    path = resolve(scene)
    doc = yaml.safe_load(path.read_text()) or {}
    presets, reference = {}, {}
    for preset, data in (doc.get('presets') or {}).items():
        data = data or {}
        out = {'models': _entries(preset, data.get('models')), 'pool': _entries(preset, data.get('pool'))}
        if data.get('pool_count'):
            out['pool_count'] = list(data['pool_count'])
        presets[str(preset)] = out
        reference[str(preset)] = {e['name']: e['pose'] for e in _entries(preset, data.get('reference'))}
    if doc.get('placement_areas'):
        _log.warning('%s: placement_areas belong in the world layout (config/worlds/<world>.yaml); ignored', path.name)
    return Scene(path, str(doc.get('world') or ''), str(doc.get('active_preset') or ''), presets, reference)


def _radius(spec):
    """Clearance radius of a task model: the one written (0 = blocks nothing), else the measured one of its uri in
    config/object_catalog.yaml, else 0."""
    if spec.get('radius') is not None:
        return float(spec['radius'])
    if spec.get('uri'):
        from sobits_sim_worlds.worldgen import catalog
        return float(catalog.entry(str(spec['uri'])).get('radius', 0.0))
    return 0.0


def _entries(preset, block):
    """{name: spec} -> resetter entries in file order."""
    entries = []
    for name, spec in (block or {}).items():
        spec = spec or {}
        pose = spec.get('pose') or {}
        missing = [k for k in POSE_FIELDS[:3] if k not in pose]
        if missing:
            _log.warning('preset %r: model %r has no pose %s -- skipped', preset, name, '/'.join(missing))
            continue
        entry = {'name': str(name), 'pose': {k: float(pose.get(k, 0.0)) for k in POSE_FIELDS}}
        randomize = {}
        for k, bounds in (spec.get('randomize') or {}).items():
            if k in POSE_FIELDS and len(bounds) == 2:
                randomize[k] = list(bounds)
            else:
                _log.warning('preset %r: %r randomize.%s needs a pose field and 2 values -- ignored', preset, name, k)
        if randomize:
            entry['randomize'] = randomize
        entry['radius'] = _radius(spec)
        if spec.get('uri'):
            entry['uri'] = str(spec['uri'])
        if True in spec:  # YAML reads a bare `on:` key as the boolean true
            _log.warning('preset %r: %r has a key `on:` (YAML reads it as true); write on_surface: -- skipped',
                         preset, name)
            continue
        if spec.get('on_surface'):
            on = spec['on_surface'] if isinstance(spec['on_surface'], dict) else {'model': spec['on_surface']}
            if not on.get('model'):
                _log.warning('preset %r: %r on_surface: needs a model (the furniture it stands on) -- skipped',
                             preset, name)
                continue
            entry['on'] = {'model': str(on['model']), 'surface': str(on.get('surface') or '')}
        entries.append(entry)
    return entries
