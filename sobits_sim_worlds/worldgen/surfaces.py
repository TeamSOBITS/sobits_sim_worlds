"""Where objects can stand on furniture (config/model_surfaces.yaml): for each model its flat surfaces, rectangles in
the model frame. A world places the model; world_rect() gives the surface in the world, frame() its centre as the
frame of an on_surface pose, sample() a point on it. A model marked objects: false (a chair, a sofa, a bed) has its
surfaces, but random objects only go there when a task names it (for_objects)."""

import math
from functools import lru_cache
from pathlib import Path

import yaml

FILE = Path(__file__).resolve().parents[2] / 'config' / 'model_surfaces.yaml'
DEFAULT = 'top'
HEADER = '''# Surfaces of furniture models where objects can stand: rectangles in the model frame (ADR 0006).
#   <model>:                 model:// name, or fuel_<name> for a Fuel model
#     surfaces:
#       <surface>: {center: [x, y], size: [x, y], z: <height>, clearance: <free height above, if something is>}
#     objects: false         random objects do not go on this model unless a task names it (seats, beds, a bin): policy,
#                            written by hand and kept by scripts/measure_models.py
#     manual: true           only for an entry written by hand, which scripts/measure_models.py then leaves alone
#                            (none is: every entry below was found)
# An empty surfaces: {} says the model has none (people, plants, a TV: found so, not written by hand). A task names a
# model of its world and one of these surfaces: on_surface: {model, surface} of a model, or the surfaces of its
# random: block (default top); without a surface list, random objects use every surface of every model of the world
# except those marked objects: false and those above max_height.
# Found by scripts/measure_models.py surfaces --layouts --write: flat, upward, free rectangles of the collisions that
# are flat in the visual too (a box collision around a plant is not a surface); slivers beside a larger one dropped.'''


@lru_cache(maxsize=None)
def _load(path):
    return yaml.safe_load(Path(path).read_text()) or {} if Path(path).is_file() else {}


def load(path=None):
    """{model name: {surfaces: {name: {center, size, z, clearance?}}, objects?: False, manual?}} (a copy)."""
    return {k: {'surfaces': dict((v or {}).get('surfaces') or {}),
                **({'objects': False} if (v or {}).get('objects') is False else {}),
                **({'manual': True} if (v or {}).get('manual') else {})}
            for k, v in _load(str(path or FILE)).items()}


def dump(entries):
    lines = [HEADER]
    for name in sorted(entries):
        e = entries[name]
        flags = ''.join(', %s' % f for f, on in (('objects: false', e.get('objects') is False),
                                                  ('manual: true', e.get('manual'))) if on)
        if not e.get('surfaces'):
            lines.append('%s: {surfaces: {}%s}' % (name, flags))
            continue
        lines.append('%s:' % name)
        if e.get('objects') is False:
            lines.append('  objects: false')
        if e.get('manual'):
            lines.append('  manual: true')
        lines.append('  surfaces:')
        for s, v in e['surfaces'].items():
            lines.append('    %s: %s' % (s, yaml.safe_dump(v, default_flow_style=True, width=1000).strip()))
    return '\n'.join(lines) + '\n'


def model_key(uri):
    from sobits_sim_worlds.worldgen import compose
    return compose.model_name(uri)


def of(uri, path=None):
    """{surface name: {...}} of the model a uri places; None when the model is not listed at all."""
    e = _load(str(path or FILE)).get(model_key(uri))
    return None if e is None else dict(e.get('surfaces') or {})


def for_objects(uri, path=None):
    """Whether random objects may go on the model a uri places without a task naming it (not marked objects: false)."""
    return (_load(str(path or FILE)).get(model_key(uri)) or {}).get('objects') is not False


def surface_name(uri, name=None, path=None):
    """The name of one surface of a model: name itself, else top, else its highest. Raises naming what the model
    has."""
    found = of(uri, path)
    if found is None:
        raise KeyError('%s is not in %s (scripts/measure_models.py surfaces %s --write)'
                       % (uri, Path(path or FILE).name, model_key(uri)))
    if name:
        if name not in found:
            raise KeyError('%s has no surface %r (it has: %s)' % (uri, name, ', '.join(found) or 'none'))
        return name
    if not found:
        raise KeyError('%s has no surface to place objects on' % uri)
    return DEFAULT if DEFAULT in found else max(found, key=lambda k: found[k]['z'])


def surface(uri, name=None, path=None):
    """One surface of a model: the named one, else top, else its highest. Raises naming what the model has."""
    return of(uri, path)[surface_name(uri, name, path)]


def frame(pose, s):
    """The frame {x, y, z, yaw} in the world of a surface s of a model at pose: the surface centre, turned with the
    model (the model is taken as upright). An on_surface pose is given in it (geometry.in_frame / to_frame)."""
    r = world_rect(pose, s)
    yaw = pose.get('yaw', 0.0) if isinstance(pose, dict) else pose[5]
    return {'x': r['x'], 'y': r['y'], 'z': r['z'], 'yaw': float(yaw)}


def world_rect(pose, s, edge_margin=0.0):
    """A surface of a model at pose ({x, y, z, yaw} or 6 floats) as a rectangle in the world:
    {x, y, yaw, hx, hy, z, clearance, size}; hx / hy are the half sides left inside edge_margin, size the whole
    surface."""
    if not isinstance(pose, dict):
        pose = dict(zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), pose))
    yaw = float(pose.get('yaw', 0.0)) + float(s.get('yaw', 0.0))
    c, sn = math.cos(float(pose.get('yaw', 0.0))), math.sin(float(pose.get('yaw', 0.0)))
    cx, cy = s['center']
    hx, hy = s['size'][0] / 2.0 - edge_margin, s['size'][1] / 2.0 - edge_margin
    if hx <= 0.0 or hy <= 0.0:
        raise ValueError('edge_margin %s leaves nothing of a %s x %s surface' % (edge_margin, *s['size']))
    return {'x': float(pose.get('x', 0.0)) + c * cx - sn * cy, 'y': float(pose.get('y', 0.0)) + sn * cx + c * cy,
            'yaw': yaw, 'hx': hx, 'hy': hy, 'z': float(pose.get('z', 0.0)) + float(s['z']),
            'clearance': s.get('clearance'), 'size': list(s['size'])}


def sample(rect, rng):
    """A uniform point (x, y) of a world rectangle."""
    u, v = rng.uniform(-rect['hx'], rect['hx']), rng.uniform(-rect['hy'], rect['hy'])
    c, s = math.cos(rect['yaw']), math.sin(rect['yaw'])
    return rect['x'] + c * u - s * v, rect['y'] + s * u + c * v
