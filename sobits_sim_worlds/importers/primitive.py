"""Primitive models on demand: primitive://<name> uris for plain shapes (stdlib + PyYAML).

A box, cylinder or sphere needs no meshes, so it is neither a model folder nor uploaded to Hugging Face:
config/primitive_models.yaml holds its recipe and each simulator's file is written from it when first used.

  box_to_pick:
    shape: box                  # box (size: [x, y, z]), cylinder (radius, length) or sphere (radius), metres
    size: [0.075, 0.075, 0.075]
    mass: 0.3                   # kg; the inertia is the solid shape's
    color: [0.2, 0.4, 0.8, 1]   # rgba
    friction: 1.5               # all three simulators
    kp: 1.0e6                   # optional, Gazebo (ODE) contact stiffness / damping
    kd: 1.0
    static: false               # optional

Gazebo: model_sdf() is the <model> a world embeds (layout.compose_sdf writes it inline); a runtime spawn gets the file
<cache>/<name>/model.sdf. Isaac Sim: <cache>/<name>/<name>.usda (one rigid body link, as gz-usd sdf2usd writes models).
MuJoCo: <cache>/<name>/<name>.xml (one free body, as gz-mujoco sdf2mjcf writes models). The cache is
$SOBITS_PRIMITIVE_ROOT, else <asset root>/primitive/ (never published); a file is rewritten when its recipe changes.
"""
import json
import os
import re
from pathlib import Path

from sobits_sim_worlds.export.mjcf_postprocess import priority_of

SCHEME = 'primitive://'
SIMS = ('isaac', 'mujoco', 'gz')
PKG = Path(__file__).resolve().parents[2]
MANIFEST = PKG / 'config' / 'primitive_models.yaml'
SHAPES = ('box', 'cylinder', 'sphere')
_NAME_RE = re.compile(r'^[a-z0-9][a-z0-9_]*$')
_INFO = 'primitive.json'


def is_primitive(uri):
    return isinstance(uri, str) and uri.startswith(SCHEME)


def parse_uri(uri):
    """'primitive://box_to_pick' -> 'box_to_pick' (an entry of config/primitive_models.yaml)."""
    if not is_primitive(uri):
        raise ValueError('not a primitive uri: %r' % (uri,))
    name = uri[len(SCHEME):].strip('/')
    if not _NAME_RE.match(name):
        raise ValueError('bad primitive model name in %r (lower case, digits, _)' % uri)
    return name


def entries(path=MANIFEST):
    import yaml
    try:
        return yaml.safe_load(Path(path).read_text()) or {}
    except FileNotFoundError:
        return {}


def entry(name, path=MANIFEST):
    """The checked recipe of a primitive model; KeyError when config/primitive_models.yaml does not list it."""
    e = entries(path).get(name)
    if e is None:
        raise KeyError('primitive model %r is not in %s' % (name, path))
    problems = recipe_problems(name, e)
    if problems:
        raise ValueError('; '.join(problems))
    return e


def recipe_problems(name, e):
    """What is wrong with a recipe ([] when nothing)."""
    out = []
    shape = (e or {}).get('shape')
    if shape not in SHAPES:
        return ['%s: shape must be one of %s' % (name, ', '.join(SHAPES))]
    need = {'box': ('size',), 'cylinder': ('radius', 'length'), 'sphere': ('radius',)}[shape] + ('mass',)
    out += ['%s: missing %s' % (name, k) for k in need if k not in e]
    if shape == 'box' and 'size' in e and (len(e['size']) != 3 or min(e['size']) <= 0):
        out.append('%s: size must be 3 positive lengths' % name)
    if 'mass' in e and not float(e['mass']) > 0:
        out.append('%s: mass must be positive' % name)
    return out


def _dims(e):
    """(geometry kind, half sizes for MuJoCo, full sizes for USD scale, SDF geometry body)."""
    shape = e['shape']
    if shape == 'box':
        x, y, z = (float(v) for v in e['size'])
        return (x / 2, y / 2, z / 2), (x, y, z), '<box><size>%s %s %s</size></box>' % (_n(x), _n(y), _n(z))
    r = float(e['radius'])
    if shape == 'sphere':
        return (r,), (2 * r, 2 * r, 2 * r), '<sphere><radius>%s</radius></sphere>' % _n(r)
    h = float(e['length'])
    return (r, h / 2), (2 * r, 2 * r, h), '<cylinder><radius>%s</radius><length>%s</length></cylinder>' % (_n(r), _n(h))


def inertia(e):
    """(ixx, iyy, izz) of the solid shape about its centre."""
    m, shape = float(e['mass']), e['shape']
    if shape == 'box':
        x, y, z = (float(v) for v in e['size'])
        return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12
    r = float(e['radius'])
    if shape == 'sphere':
        i = 2 * m * r * r / 5
        return i, i, i
    h = float(e['length'])
    i = m * (3 * r * r + h * h) / 12
    return i, i, m * r * r / 2


def _n(v):
    return ('%.9g' % float(v)).replace('e+0', 'e').replace('e-0', 'e-')


def _rgba(e):
    c = list(e.get('color') or [0.7, 0.7, 0.7, 1])
    return [float(v) for v in (c + [1])[:4]]


def model_sdf(name, e=None, indent=''):
    """The SDF <model> of a primitive (Gazebo)."""
    e = e if e is not None else entry(name)
    _, _, geom = _dims(e)
    ixx, iyy, izz = inertia(e)
    mu = _n(e.get('friction', 1.0))
    contact = ''
    if 'kp' in e or 'kd' in e:
        contact = ('<contact><ode><kp>%s</kp><kd>%s</kd><min_depth>0.001</min_depth></ode></contact>'
                   % (_n(e.get('kp', 1e13)), _n(e.get('kd', 1.0))))
    rgba = ' '.join(_n(v) for v in _rgba(e))
    lines = [
        '<model name="%s">' % name,
        '  <static>%s</static>' % ('true' if e.get('static') else 'false'),
        '  <link name="link">',
        '    <inertial><mass>%s</mass><inertia><ixx>%s</ixx><ixy>0</ixy><ixz>0</ixz><iyy>%s</iyy><iyz>0</iyz>'
        '<izz>%s</izz></inertia></inertial>' % (_n(e['mass']), _n(ixx), _n(iyy), _n(izz)),
        '    <collision name="collision"><geometry>%s</geometry><surface><friction><ode><mu>%s</mu><mu2>%s</mu2>'
        '</ode></friction>%s</surface></collision>' % (geom, mu, mu, contact),
        '    <visual name="visual"><geometry>%s</geometry><material><ambient>%s</ambient><diffuse>%s</diffuse>'
        '<specular>0.05 0.05 0.05 1</specular></material></visual>' % (geom, rgba, rgba),
        '  </link>',
        '</model>',
    ]
    return ''.join(indent + line + '\n' for line in lines)


def world_model_sdf(model, indent='    '):
    """A layout model with a primitive:// uri as the <model> a world embeds: named and posed like the layout's."""
    name = parse_uri(model['uri'])
    text = model_sdf(name, indent=indent)
    p = model['pose']
    pose = ' '.join(_n(p.get(k, 0.0)) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'))
    text = text.replace('<model name="%s">' % name, '<model name="%s">' % model['name'], 1)
    static = 'true' if model.get('static') else 'false'
    return re.sub(r'<static>\w+</static>', '<static>%s</static>\n%s  <pose>%s</pose>' % (static, indent, pose),
                  text, count=1)


def model_usda(name, e=None):
    """The USD of a primitive (Isaac Sim): Xform <name> / Xform link (rigid body, mass) / visual and collision."""
    e = e if e is not None else entry(name)
    _, scale, _ = _dims(e)
    ixx, iyy, izz = inertia(e)
    prim = {'box': 'Cube', 'sphere': 'Sphere', 'cylinder': 'Cylinder'}[e['shape']]
    if prim == 'Cube':
        geom = ('                double size = 1\n                float3 xformOp:scale = (%s, %s, %s)\n'
                '                uniform token[] xformOpOrder = ["xformOp:scale"]\n' % tuple(_n(s) for s in scale))
    elif prim == 'Sphere':
        geom = '                double radius = %s\n' % _n(e['radius'])
    else:
        geom = ('                uniform token axis = "Z"\n                double height = %s\n'
                '                double radius = %s\n' % (_n(e['length']), _n(e['radius'])))
    r, g, b, a = _rgba(e)
    mu = _n(e.get('friction', 1.0))
    s = ['#usda 1.0', '(', '    defaultPrim = "%s"' % name, '    metersPerUnit = 1', '    upAxis = "Z"', ')', '',
         'def Xform "%s"' % name, '{',
         '    def Xform "link" (', '        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]', '    )',
         '    {',
         '        point3f physics:centerOfMass = (0, 0, 0)',
         '        float3 physics:diagonalInertia = (%s, %s, %s)' % (_n(ixx), _n(iyy), _n(izz)),
         '        float physics:mass = %s' % _n(e['mass']),
         '        quatf physics:principalAxes = (1, 0, 0, 0)']
    if e.get('static'):
        s.append('        bool physics:kinematicEnabled = 1')
    for part, api, mat in (('visual', '"MaterialBindingAPI"', 'Material_0'),
                           ('collision', '"PhysicsCollisionAPI", "MaterialBindingAPI"', 'MaterialPhysics_0')):
        s += ['', '        def Xform "%s"' % part, '        {']
        if part == 'collision':
            s.append('            uniform token purpose = "guide"')
        s += ['            def %s "geometry" (' % prim, '                prepend apiSchemas = [%s]' % api,
              '            )', '            {']
        binding = 'material:binding:physics' if part == 'collision' else 'material:binding'
        s.append('                rel %s = </%s/Looks/%s>%s' % (
            binding, name, mat, ' (\n                    bindMaterialAs = "weakerThanDescendants"\n                )'
            if part == 'collision' else ''))
        if part == 'visual':
            s.append('                color3f[] primvars:displayColor = [(%s, %s, %s)]' % (_n(r), _n(g), _n(b)))
        s += [geom.rstrip('\n'), '            }', '        }']
    s += ['    }', '',
          '    def Scope "Looks"', '    {',
          '        def Material "Material_0"', '        {',
          '            token outputs:surface.connect = </%s/Looks/Material_0/PreviewSurface.outputs:surface>' % name,
          '', '            def Shader "PreviewSurface"', '            {',
          '                uniform token info:id = "UsdPreviewSurface"',
          '                color3f inputs:diffuseColor = (%s, %s, %s)' % (_n(r), _n(g), _n(b)),
          '                float inputs:opacity = %s' % _n(a),
          '                float inputs:roughness = 0.5',
          '                token outputs:surface', '            }', '        }', '',
          '        def Material "MaterialPhysics_0" (',
          '            prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"]', '        )', '        {',
          '            float physics:dynamicFriction = %s' % mu,
          '            float physics:restitution = 0',
          '            float physics:staticFriction = %s' % mu,
          '            token physxMaterial:frictionCombineMode = "average"',
          '            token physxMaterial:restitutionCombineMode = "average"',
          '        }', '    }', '}', '']
    return '\n'.join(s)


def model_mjcf(name, e=None):
    """The MJCF of a primitive (MuJoCo): one free body "link" with a collision and a visual geom."""
    e = e if e is not None else entry(name)
    half, _, _ = _dims(e)
    ixx, iyy, izz = inertia(e)
    kind = e['shape']
    size = ' '.join(_n(v) for v in half)
    rgba = ' '.join(_n(v) for v in _rgba(e))
    mu = _n(e.get('friction', 1.0))
    joint = '' if e.get('static') else '\n      <freejoint name="freejoint"/>'
    level = priority_of(mu)  # the lower friction wins a floor contact (export.mjcf_postprocess)
    priority = '' if level is None else ' priority="%d"' % level
    return ('<mujoco model="%s">\n'
            '  <asset>\n    <material name="material_0" specular="0.05" rgba="%s"/>\n  </asset>\n'
            '  <worldbody>\n'
            '    <body name="link" pos="0 0 0" quat="1 0 0 0">\n'
            '      <inertial pos="0 0 0" mass="%s" diaginertia="%s %s %s"/>\n'
            '      <geom name="collision" type="%s" group="3" size="%s" friction="%s 0.005 0.0001"%s/>\n'
            '      <geom name="visual" type="%s" contype="0" conaffinity="0" group="0" size="%s" material="material_0"/>'
            '%s\n'
            '    </body>\n'
            '  </worldbody>\n'
            '</mujoco>\n' % (name, rgba, _n(e['mass']), _n(ixx), _n(iyy), _n(izz), kind, size, mu, priority,
                             kind, size, joint))


def cache_root(asset_root=None):
    """$SOBITS_PRIMITIVE_ROOT, else <asset root>/primitive (asset root: $SOBITS_SIM_ASSET_ROOT or export/)."""
    env = os.environ.get('SOBITS_PRIMITIVE_ROOT', '')
    if env:
        return Path(os.path.expanduser(env)).resolve()
    if asset_root is None:
        from sobits_sim_worlds.sim_control.profiles import default_asset_root
        asset_root = default_asset_root()
    return Path(asset_root) / 'primitive'


def sim_file(sim, name, root=None):
    d = Path(root or cache_root()) / name
    return {'isaac': d / (name + '.usda'), 'mujoco': d / (name + '.xml'), 'gz': d / 'model.sdf'}[sim]


def _write(path, text):
    """Write text when it differs, atomically (parallel launches write the same files)."""
    if path.is_file() and path.read_text() == text:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name('.%s.%d.tmp' % (path.name, os.getpid()))
    tmp.write_text(text)
    os.replace(tmp, path)


def ensure(uri, sim, asset_root=None, manifest=MANIFEST):
    """Path of the file `sim` loads for a primitive uri, written from its recipe (again when the recipe changed).
    The model.sdf is written for every simulator: the composers read a model's SDF next to its file."""
    if sim not in SIMS:
        raise ValueError('unknown simulator %r' % sim)
    name = parse_uri(uri)
    e = entry(name, manifest)
    root = cache_root(asset_root)
    d = root / name
    _write(d / 'model.sdf', '<?xml version="1.0" ?>\n<sdf version="1.10">\n%s</sdf>\n' % model_sdf(name, e, '  '))
    _write(d / 'model.config', '<?xml version="1.0"?>\n<model>\n  <name>%s</name>\n  <version>1.0</version>\n'
                               '  <sdf version="1.10">model.sdf</sdf>\n  <description>primitive://%s, generated from '
                               'config/primitive_models.yaml</description>\n</model>\n' % (name, name))
    if sim == 'isaac':
        _write(sim_file(sim, name, root), model_usda(name, e))
    elif sim == 'mujoco':
        _write(sim_file(sim, name, root), model_mjcf(name, e))
    _write(d / _INFO, json.dumps({'recipe': e}, sort_keys=True, indent=1) + '\n')
    return sim_file(sim, name, root)

