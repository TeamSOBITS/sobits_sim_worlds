"""World layouts (ADR 0006): a world is a shell plus a YAML layout (stdlib + PyYAML, no ROS imports).

The shell (worlds/shells/<shell>.world.xacro) holds what makes the building: walls, floor, doors, lights, the
physics and plugins. config/worlds/<world>.yaml lists the models placed in it:

  shell: rcw2026_arena_infra  # worlds/shells/rcw2026_arena_infra.world.xacro
  closed: false               # optional default of the shell's `closed` xacro arg
  doors: closed               # optional: the entrance doors, open, closed or none (no door; default: the
                              #   shell's); per door:
                              #   doors: {upper: closed, lower: open}  (the shell's door_<name> xacro args)
  args: {person_sofa: none}   # optional: defaults of ${name} in the model uris below; world_args (launch) override
                              #   them, and a model whose uri names `none` is left out
  extends: rcw2026_arena      # optional: start from another layout (its shell, closed and models)
  base: rcw2026_arena         # written by dump() for a flat copy of a variant: the root of its extends chain
  remove: [bed_cushion]       # optional, with extends: drop these models of the parent
  static:                     # furniture: part of the world when it loads, never moves
    bedroom_bed: {uri: model://rcw26_bed, pose: {x: 1.174, y: 0.644, z: 0.0, yaw: 0.0}}
  articulated:                # furniture with moving parts (a door, a tray): not frozen, so its joints work; the
                              #   model anchors itself to the world (a fixed joint), like the entrance doors
    washing_machine: {uri: model://washing_machine, pose: {x: 1.375, y: -3.62, z: 0.0, yaw: 1.5708}}

A model of a child layout replaces the parent's model of the same name (args and doors merge the same way).
A layout holds furniture only: the objects, loose things like a basket or a cushion included, and where random
objects go (a random: block), are a task's (config/tasks, scene.spec). A dynamic: key is refused (it held both
kinds until 2026-12-08); a placement_areas key is warned about and ignored.
Poses: x / y / z in metres, roll / pitch / yaw in radians (missing fields are 0), as in the scene files (ADR 0003).

Other packages add layouts by registering an ament resource of type sobits_sim_worlds_layouts whose content is their
layout folder relative to their share directory (CMake: ament_index_register_resource(sobits_sim_worlds_layouts
CONTENT "config/worlds")); a bare name is looked up in this package first, then in theirs.

A shell may be shared by layouts (rcjo2025_arena_infra): when its world is named after the shell itself, the composed
world takes the layout's name (world_name); a shell with another world name keeps it.

compose_sdf() gives the Gazebo world: the expanded shell with one <include> per model. The Isaac Sim and MuJoCo
worlds are composed from the same layout (exported shell + exported models).
"""
import logging
import os
import re
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from sobits_sim_worlds.assets.layout import PKG
from sobits_sim_worlds.geometry import POSE_FIELDS

LAYOUTS_DIR = PKG / 'config' / 'worlds'
RESOURCE_TYPE = 'sobits_sim_worlds_layouts'  # ament resource of packages that add layouts (content: share-relative dir)
SHELLS_DIR = PKG / 'worlds' / 'shells'
SHELL_EXT = '.world.xacro'
KINDS = ('static', 'articulated')

_log = logging.getLogger(__name__)


@dataclass
class Layout:
    name: str
    path: Path
    shell: str = ''
    closed: object = None                          # None: the shell's default
    base: str = ''                                 # root of the extends chain ('' = this layout)
    doors: object = None                           # None, 'open' / 'closed' / 'none', or {door: state}
    args: dict = field(default_factory=dict)       # the values ${name} in the uris were resolved with
    models: list = field(default_factory=list)     # [{'name', 'uri', 'pose', 'static'}], in file order

    @property
    def static(self):
        return [m for m in self.models if m['static']]

    @property
    def articulated(self):
        return [m for m in self.models if not m['static']]

    def shell_path(self, shells_dir=None):
        return Path(shells_dir or SHELLS_DIR) / (self.shell + SHELL_EXT)


def layout_dirs(layouts_dir=None):
    """Where bare layout names are looked up: layouts_dir alone if given, else config/worlds here, then the layout
    folders other packages register (RESOURCE_TYPE; none without ament_index_python)."""
    if layouts_dir:
        return [Path(layouts_dir)]
    dirs = [LAYOUTS_DIR]
    try:
        from ament_index_python.resources import get_resource, get_resources
    except ImportError:
        return dirs
    for package in sorted(get_resources(RESOURCE_TYPE)):
        content, prefix = get_resource(RESOURCE_TYPE, package)
        dirs.append(Path(prefix) / 'share' / package / content.strip())
    return dirs


def resolve(world, layouts_dir=None):
    """A layout name (config/worlds/<name>.yaml here or in a registered package) or a file path -> Path."""
    path = Path(os.path.expanduser(str(world)))
    if path.suffix in ('.yaml', '.yml') and path.is_file():
        return path
    name = path.name[:-len('.yaml')] if path.name.endswith('.yaml') else path.name
    dirs = layout_dirs(layouts_dir)
    for d in dirs:
        if (d / (name + '.yaml')).is_file():
            return d / (name + '.yaml')
    raise FileNotFoundError('no world layout %r (not a file, not in %s)' % (str(world), ', '.join(map(str, dirs))))


def exists(world, layouts_dir=None):
    try:
        resolve(world, layouts_dir)
        return True
    except FileNotFoundError:
        return False


def names(layouts_dir=None):
    return sorted({p.stem for d in layout_dirs(layouts_dir) if d.is_dir() for p in d.glob('*.yaml')})


def has_closed(lay, shells_dir=None):
    """Whether the layout's shell declares the closed xacro arg (a closed variant exists)."""
    return 'name="closed"' in lay.shell_path(shells_dir).read_text()


DOOR_STATES = ('open', 'closed', 'none')  # none: no door model, the gap stays open


def door_args(doors):
    """The shell's xacro args of a layout's doors: 'closed' -> {doors: closed}; {upper: closed} -> {door_upper: ...}."""
    if doors is None:
        return {}
    if isinstance(doors, dict):
        return {'door_%s' % k: v for k, v in doors.items()}
    return {'doors': doors}


def doors_tag(doors):
    """Suffix of the shell tag for a layout's doors: '' without a doors key (the shell's defaults), else every door
    state it sets ('closed' -> _doors_closed; {upper: closed, lower: open} -> _doors_lower_open_upper_closed)."""
    if doors is None:
        return ''
    if isinstance(doors, dict):
        return '_doors_' + '_'.join('%s_%s' % kv for kv in sorted(doors.items()))
    return '_doors_' + doors


def variant(lay, closed=False, shells_dir=None):
    """(closed, world tag, shell tag) of a layout for a requested closed value. The layout's own closed: wins; a shell
    without the closed arg has no closed variant. Tags name the exported files: <name>[_closed] and
    <shell>[_closed][_doors_...] (no _closed in the world tag when the layout itself fixes closed:
    rcjo2026_data_collection_closed; a doors suffix when the layout sets doors: rcjo2025_arena_infra_doors_closed)."""
    if lay.closed is not None:
        closed = bool(lay.closed)
    else:
        closed = bool(closed) and has_closed(lay, shells_dir)
    tag = lay.name + ('_closed' if closed and lay.closed is None else '')
    return closed, tag, lay.shell + ('_closed' if closed else '') + doors_tag(lay.doors)


def pose(raw, where=''):
    """A pose mapping with all six fields as floats."""
    raw = raw or {}
    unknown = set(raw) - set(POSE_FIELDS)
    if unknown:
        raise ValueError('%s: unknown pose fields %s' % (where, sorted(unknown)))
    return {k: float(raw.get(k, 0.0)) for k in POSE_FIELDS}


def _doors(raw, where):
    if raw is None:
        return None
    states = raw.values() if isinstance(raw, dict) else [raw]
    bad = [v for v in states if v not in DOOR_STATES]
    if bad:
        raise ValueError('%s: doors must be %s (or a mapping door: state), not %s'
                         % (where, ' / '.join(DOOR_STATES), bad))
    return {str(k): v for k, v in raw.items()} if isinstance(raw, dict) else raw


def _resolve_uris(models, args, where):
    """Models with ${name} in their uri resolved from args; a model resolving to `none` (or '') is left out."""
    out = []
    for m in models:
        def sub(match):
            if match.group(1) not in args:
                raise ValueError('%s: model %r uses ${%s}, which args does not define'
                                 % (where, m['name'], match.group(1)))
            return str(args[match.group(1)])
        uri = re.sub(r'\$\{(\w+)\}', sub, m['uri'])
        if uri != m['uri'] and uri.split('://')[-1].strip('/') in ('', 'none'):
            continue
        out.append(dict(m, uri=uri))
    return out


def _models(doc, where):
    out = []
    for kind in KINDS:
        for name, e in (doc.get(kind) or {}).items():
            e = e or {}
            if not e.get('uri'):
                raise ValueError('%s: %s model %r has no uri' % (where, kind, name))
            out.append({'name': str(name), 'uri': str(e['uri']), 'pose': pose(e.get('pose'), '%s: %s' % (where, name)),
                        'static': kind == 'static'})
    seen = set()
    for m in out:
        if m['name'] in seen:
            raise ValueError('%s: model %r is listed twice' % (where, m['name']))
        seen.add(m['name'])
    return out


def _load_raw(world, layouts_dir=None, _seen=()):
    """The Layout of a world with `extends` resolved; uris still hold their ${name}."""
    path = resolve(world, layouts_dir)
    if path in _seen:
        raise ValueError('layout %s extends itself (%s)' % (path.stem, ' -> '.join(p.stem for p in _seen)))
    doc = yaml.safe_load(path.read_text()) or {}
    if 'dynamic' in doc:
        raise ValueError('%s: dynamic: is no longer a layout key: furniture with moving parts goes under articulated:, '
                         'loose objects (a basket, a cushion) into a task (config/tasks/<task>.yaml)' % path.name)
    if 'placement_areas' in doc:
        _log.warning("%s: placement_areas is ignored: where random objects go belongs to a task's random: block "
                     "(config/tasks/<task>.yaml, e.g. %s_random.yaml)", path.name, path.stem)
    unknown = (set(doc) - {'shell', 'closed', 'extends', 'remove', 'base', 'doors', 'args', 'placement_areas'}
               - set(KINDS))
    if unknown:
        raise ValueError('%s: unknown keys %s' % (path.name, sorted(unknown)))
    models = _models(doc, path.name)
    if doc.get('extends'):
        # the parent: next to the child (or in layouts_dir), else wherever a bare name is found (another package's)
        parent_dir = layouts_dir if exists(doc['extends'], layouts_dir or path.parent) else None
        parent = _load_raw(doc['extends'], parent_dir, _seen + (path,))
        removed = set(doc.get('remove') or [])
        missing = removed - {m['name'] for m in parent.models}
        if missing:
            raise ValueError('%s: remove names models %s that %s does not have'
                             % (path.name, sorted(missing), parent.name))
        own = {m['name'] for m in models}
        models = [m for m in parent.models if m['name'] not in removed | own] + models
        shell = doc.get('shell') or parent.shell
        closed = doc['closed'] if 'closed' in doc else parent.closed
        base = parent.base or parent.name
        doors = _merge(parent.doors, _doors(doc.get('doors'), path.name))
        defaults = dict(parent.args, **(doc.get('args') or {}))
    else:
        if doc.get('remove'):
            raise ValueError('%s: remove needs extends' % path.name)
        shell, closed = doc.get('shell'), doc.get('closed')
        base = doc.get('base') or ''  # a flat copy (dump) keeps its root
        doors, defaults = _doors(doc.get('doors'), path.name), dict(doc.get('args') or {})
    if not shell:
        raise ValueError('%s: no shell' % path.name)
    return Layout(name=path.stem, path=path, shell=str(shell), closed=closed, models=models,
                  base='' if base == path.stem else str(base), doors=doors, args=defaults)


def _merge(parent, child):
    if child is None:
        return parent
    if isinstance(parent, dict) and isinstance(child, dict):
        return dict(parent, **child)
    return child


def load(world, layouts_dir=None, args=None):
    """The Layout of a world, with `extends` resolved and the ${name} in its uris from its args: defaults, which args
    (the world_args of a launch) override; names it does not define are ignored (they may be the shell's xacro args)."""
    lay = _load_raw(world, layouts_dir)
    values = {k: (args or {}).get(k, v) for k, v in lay.args.items()}
    lay.models = _resolve_uris(lay.models, values, lay.path.name)
    lay.args = values
    return lay


def dump(lay):
    """YAML text of a layout with extends and args resolved (the dataset copy, layouts/<world>.yaml)."""
    doc = {'shell': lay.shell}
    if lay.base:
        doc['base'] = lay.base
    if lay.closed is not None:
        doc['closed'] = bool(lay.closed)
    if lay.doors is not None:
        doc['doors'] = lay.doors
    for kind in KINDS:
        models = {m['name']: {'uri': m['uri'], 'pose': {k: v for k, v in m['pose'].items() if v}}
                  for m in lay.models if (kind == 'static') == m['static']}
        if models:
            doc[kind] = models
    head = '# World layout %s (ADR 0006), extends resolved; source: config/worlds/%s.yaml\n' % (lay.name, lay.name)
    return head + yaml.safe_dump(doc, sort_keys=False, default_flow_style=None, width=120)


def _num(v):
    s = ('%.6f' % v).rstrip('0').rstrip('.')
    return '0' if s in ('', '-0') else s


def include_xml(model, indent='    '):
    """The <include> of one layout model (a primitive:// model is written inline: it has no model folder; other
    on-demand uris include their built model folder)."""
    from sobits_sim_worlds import importers
    if model['uri'].startswith('primitive://'):
        from sobits_sim_worlds.importers import primitive
        return primitive.world_model_sdf(model, indent)
    p = model['pose']
    i = indent + '  '
    uri = model['uri']
    if importers.on_demand(uri):
        uri = 'file://' + str(importers.ensure(uri, 'gz').parent)
    from sobits_sim_worlds.assets import fuel
    if fuel.is_fuel(uri):  # model://fuel_<name> or fuel://: Gazebo takes the Fuel URL
        uri = fuel.url(uri)
    return (f"{indent}<include>\n{i}<name>{model['name']}</name>\n{i}<uri>{uri}</uri>\n"
            f"{i}<static>{1 if model['static'] else 0}</static>\n"
            f"{i}<pose>{' '.join(_num(p[k]) for k in POSE_FIELDS)}</pose>\n{indent}</include>\n")


def expand_shell(layout, closed=None, xacro_args=None, shells_dir=None):
    """The shell SDF text (xacro run with closed, the layout's doors and xacro_args, which override the doors); raises
    RuntimeError when xacro fails."""
    from sobits_sim_worlds.worldgen import xacro_expand
    args = dict(door_args(layout.doors), **(xacro_args or {}))
    closed = layout.closed if closed is None else closed
    if closed is not None:
        args['closed'] = str(closed).lower()
    return xacro_expand.expand(layout.shell_path(shells_dir), args)


def world_name(layout, shell_world):
    """The composed world's name: when the shell's world (shell_world) is named after the shell (a shared shell), the
    name of the layout at the root of the extends chain (a variant keeps its parent's world name, topics and prim
    paths); else the shell's world name."""
    return (layout.base or layout.name) if shell_world == layout.shell else shell_world


def compose_sdf(layout, closed=None, xacro_args=None, shells_dir=None, shell=None):
    """The Gazebo world SDF text: the expanded shell plus one <include> per model, before </world>.
    shell: the expanded shell's text (an exported sdf/shells/<shell>.sdf) instead of expanding the xacro."""
    if not isinstance(layout, Layout):
        layout = load(layout)
    if shell is None:
        shell = expand_shell(layout, closed, xacro_args, shells_dir)
    shell = re.sub(r"""(<world\s+name=)(['"])([^'"]+)\2""",
                   lambda m: m.group(1) + m.group(2) + world_name(layout, m.group(3)) + m.group(2), shell, count=1)
    end = shell.rfind('</world>')
    if end < 0:
        raise ValueError('%s has no </world>' % layout.shell_path(shells_dir))
    models = ''.join(include_xml(m) for m in layout.models)
    note = '    <!-- models of config/worlds/%s.yaml (ADR 0006) -->\n' % layout.name
    return shell[:end] + note + models + '  ' + shell[end:]
