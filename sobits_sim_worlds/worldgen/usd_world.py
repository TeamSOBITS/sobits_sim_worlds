"""Isaac Sim world of a layout (ADR 0006): a small USD layer over the exported shell USD (standard library only).

  compose(layout.load('rcw2026_arena'), 'export/usd/shells/rcw2026_arena_infra.usda', 'export/usd/rcw2026_arena.usda')

The layer sublayers the shell (walls, floor, doors, lights, physics scene; a shared shell, whose prim is named after
it, is referenced under the layout name instead) and adds one Xform per layout model that
references the model's exported USD (<models_dir>/<m>/<m>.usda, or a simready:// / toxsam:// uri built on first
use) at the layout pose, written the way gz-usd sdf2usd writes an <include> (translate + rotateXYZ in degrees, the
SDF name in customData). A static model placed from a dynamic model's USD gets its RigidBodyAPI / MassAPI deleted
and its mesh colliders made triangle meshes, as sdf2usd exports a static include; a dynamic placement of a static
model gets them added (mass properties from the model's SDF) and its mesh colliders made convex decompositions.
Paths are relative to the output file.
"""
import math
import os
import re
import xml.etree.ElementTree as ET

from sobits_sim_worlds.assets import fuel
from sobits_sim_worlds.geometry import parse_pose, quat_from_rpy, to_wxyz
from sobits_sim_worlds.importers import primitive, simready, toxsam
from sobits_sim_worlds.worldgen import layout

STATIC_DELETES = ('PhysicsRigidBodyAPI', 'PhysicsMassAPI', 'PhysxRigidBodyAPI')


def prim_name(name):
    """A valid USD prim name, as sdf2usd makes it (anything but letters, digits and _ becomes _)."""
    out = re.sub(r'[^A-Za-z0-9_]', '_', name)
    return '_' + out if out[:1].isdigit() else out


def model_usd(uri, models_dir):
    """Absolute path of the USD a layout uri places."""
    if primitive.is_primitive(uri):  # <asset root>/primitive/, the root holding usd/models
        return str(primitive.ensure(uri, 'isaac', os.path.dirname(os.path.dirname(os.path.abspath(models_dir)))))
    for importer, match in ((simready, simready.is_simready), (toxsam, toxsam.is_toxsam)):
        if match(uri):
            return str(importer.ensure(uri, 'isaac', os.path.dirname(os.path.abspath(models_dir))))
    from sobits_sim_worlds.worldgen.compose import model_name
    m = model_name(uri)  # model:// or a Fuel URL (exported as fuel_<name>)
    if m is None:
        raise ValueError('unsupported uri %r' % uri)
    return os.path.join(os.path.abspath(models_dir), m, m + '.usda')


def physics_prims(usd_path):
    """(rigid bodies, convex mesh colliders, triangle mesh colliders, top-level prims) of a model USD: relative prim
    paths below the default prim.

    A text scan of the exported .usda: gz-usd writes one Xform per link with PhysicsRigidBodyAPI in its metadata, and
    physics:approximation "convexDecomposition" on the mesh colliders of rigid bodies (sdf_parser/Collision.cc)."""
    stack, rigid, convex, triangle, top = [], [], [], [], []
    for line in open(usd_path).read().splitlines():
        m = re.match(r'(\s*)(?:def|over)\s+(?:\w+\s+)?"([^"]+)"', line)
        if m:
            del stack[len(m.group(1)) // 4:]
            stack.append(m.group(2))
            if len(stack) == 2:
                top.append(m.group(2))
            continue
        owner = '/'.join(stack[1:(len(line) - len(line.lstrip())) // 4])  # metadata and attributes: one level in
        if not owner:
            continue
        if 'PhysicsRigidBodyAPI' in line and 'apiSchemas' in line:
            rigid.append(owner)
        elif re.search(r'physics:approximation\s*=\s*"convexDecomposition"', line):
            convex.append(owner)
        elif re.search(r'physics:approximation\s*=\s*"none"', line):
            triangle.append(owner)
    return rigid, convex, triangle, top


def rigid_body_prims(usd_path):
    """Relative paths (below the default prim) of the prims of a model USD that apply PhysicsRigidBodyAPI."""
    return physics_prims(usd_path)[0]


def model_sdf(uri, usd_path):
    """SDF of a layout uri: model:// from the model roots, a Fuel URL from the Fuel cache, else the model.sdf next to
    its USD (simready / toxsam)."""
    if uri.startswith('model://') or fuel.is_fuel(uri):
        from sobits_sim_worlds.assets.sdf_models import resolve_uri
        return str(resolve_uri(uri, download=False))
    return os.path.join(os.path.dirname(usd_path), 'model.sdf')


def default_prim(usd_path):
    """defaultPrim of a .usda (from its header)."""
    with open(usd_path) as f:
        head = f.read(4096)
    m = re.search(r'defaultPrim\s*=\s*"([^"]+)"', head)
    if not m:
        raise ValueError('%s has no defaultPrim' % usd_path)
    return m.group(1)


def _f(v):
    s = ('%.9g' % v)
    return '0' if s in ('-0', '0') else s


def _over_tree(overrides, indent):
    """Nested `over` prims for {relative prim path: (metadata lines, attribute lines)}, shared prefixes merged."""
    tree = {}
    for path, spec in overrides.items():
        node = tree
        for part in path.split('/'):
            node = node.setdefault(part, {})
        node[None] = spec
    lines = []

    def emit(node, pad):
        for name, child in node.items():
            if name is None:
                continue
            meta, attrs = child.get(None, ((), ()))
            if meta:
                lines.extend(['%sover "%s" (' % (pad, name)] + ['%s    %s' % (pad, x) for x in meta] + ['%s)' % pad])
            else:
                lines.append('%sover "%s"' % (pad, name))
            lines.append('%s{' % pad)
            lines.extend('%s    %s' % (pad, x) for x in attrs)
            emit(child, pad + '    ')
            lines.append('%s}' % pad)
    emit(tree, indent)
    return lines


def static_overrides(rigid, convex):
    """Overrides that make a dynamic model's USD static, as sdf2usd exports a static include: no rigid body or mass,
    and triangle-mesh colliders (approximation none) instead of convex decompositions."""
    out = {}
    for path in rigid:
        out[path] = (['delete apiSchemas = [%s]' % ', '.join('"%s"' % s for s in STATIC_DELETES)], [])
    for path in convex:
        meta = out.get(path, ([], []))[0]
        out[path] = (meta, ['uniform token physics:approximation = "none"'])
    return out


def link_inertials(sdf_path):
    """{link name: (mass, centre of mass, diagonal inertia, principal axes quaternion w x y z)} of a model SDF's links
    with an <inertial>, in the link frame (as sdf2usd writes PhysicsMassAPI). Only diagonal inertia tensors."""
    out = {}
    model = ET.parse(sdf_path).getroot().find('model')
    for link in (model.findall('link') if model is not None else []):
        inertial = link.find('inertial')
        if inertial is None:
            continue
        num = lambda e, tag, d=0.0: float(e.findtext(tag) or d) if e is not None else d  # noqa: E731
        pose = parse_pose(inertial.findtext('pose'))
        tensor = inertial.find('inertia')
        if any(abs(num(tensor, t)) > 1e-12 for t in ('ixy', 'ixz', 'iyz')):
            raise ValueError('%s link %s: a static model made dynamic needs a diagonal inertia (ixy / ixz / iyz)'
                             % (sdf_path, link.get('name')))
        out[link.get('name')] = (num(inertial, 'mass', 1.0), tuple(pose[:3]),
                                 tuple(num(tensor, t, 1.0) for t in ('ixx', 'iyy', 'izz')), _quat_rpy(*pose[3:6]))
    return out


def _quat_rpy(roll, pitch, yaw):
    """(w, x, y, z), the USD order."""
    return to_wxyz(quat_from_rpy(roll, pitch, yaw))


def dynamic_overrides(inertials, top, triangle):
    """Overrides that make a static model's USD dynamic, as sdf2usd exports a dynamic include: a rigid body with the
    SDF link's mass properties on each link prim, and convex decompositions instead of triangle-mesh colliders."""
    out = {}
    for link, (mass, com, diag, axes) in inertials.items():
        prim = prim_name(link)
        if prim not in top:
            raise ValueError('link %r has no prim below the model prim (prims: %s)' % (link, ', '.join(top)))
        out[prim] = (['prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]'],
                     ['point3f physics:centerOfMass = (%s)' % ', '.join(_f(v) for v in com),
                      'float3 physics:diagonalInertia = (%s)' % ', '.join(_f(v) for v in diag),
                      'float physics:mass = %s' % _f(mass),
                      'quatf physics:principalAxes = (%s)' % ', '.join(_f(v) for v in axes)])
    if not out:
        raise ValueError('no link has an <inertial>')
    for path in triangle:
        out[path] = (out.get(path, ([], []))[0], ['uniform token physics:approximation = "convexDecomposition"'])
    return out


def spawnable(usd_path, uri, static, out_dir):
    """USD that Isaac Sim spawns for a model: usd_path itself when it is already static (static) or a rigid body
    (free), else out_dir/<model>_static.usda / _free.usda referencing it with the overrides a world layer would place
    it with (written when the model is newer). A model that cannot be made free (no SDF inertial) stays as
    exported, and so does a missing file (the simulator reports it)."""
    if not os.path.isfile(usd_path):
        return usd_path
    rigid, convex, triangle, top = physics_prims(usd_path)
    if bool(rigid) != bool(static):
        return usd_path
    if static:
        overrides = static_overrides(rigid, convex)
    else:
        try:
            overrides = dynamic_overrides(link_inertials(model_sdf(uri, usd_path)), top, triangle)
        except (ValueError, OSError, RuntimeError, ET.ParseError):
            return usd_path
    stem = os.path.splitext(os.path.basename(usd_path))[0]
    out = os.path.join(out_dir, '%s_%s.usda' % (stem, 'static' if static else 'free'))
    if os.path.isfile(out) and os.path.getmtime(out) >= os.path.getmtime(usd_path):
        return out
    prim = default_prim(usd_path)
    lines = ['#usda 1.0', '(', '    defaultPrim = "%s"' % prim, '    metersPerUnit = 1', '    upAxis = "Z"', ')', '',
             'def Xform "%s" (' % prim, '    prepend references = @%s@' % os.path.relpath(usd_path, out_dir), ')',
             '{'] + _over_tree(overrides, '    ') + ['}']
    os.makedirs(out_dir, exist_ok=True)
    tmp = out + '.tmp'
    with open(tmp, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    os.replace(tmp, out)
    return out


def model_prim(m, ref, overrides):
    """USD lines of one layout model."""
    p = m['pose']
    rot = tuple(math.degrees(p[k]) for k in ('roll', 'pitch', 'yaw'))
    lines = ['    def Xform "%s" (' % prim_name(m['name']),
             '        customData = {',
             '            dictionary sdf = {',
             '                string name = "%s"' % m['name'],
             '            }',
             '        }',
             '        prepend references = @%s@' % ref,
             '    )',
             '    {',
             '        float3 xformOp:rotateXYZ = (%s)' % ', '.join(_f(v) for v in rot),
             '        double3 xformOp:translate = (%s)' % ', '.join(_f(p[k]) for k in ('x', 'y', 'z')),
             '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]']
    if overrides:
        lines.append('')
        lines += _over_tree(overrides, '        ')
    lines.append('    }')
    return lines


def compose(lay, shell_path, out_path, models_dir=None, world_prim=None):
    """Write the Isaac Sim world layer of layout `lay` to out_path; returns out_path.

    shell_path: the shell's exported USD; models_dir: <asset root>/usd/models (default: next to the shell's usd/);
    world_prim: the prim the models go under (default: the shell's defaultPrim, the SDF world name)."""
    out_dir = os.path.dirname(os.path.abspath(out_path))
    models_dir = models_dir or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(shell_path))), 'models')
    shell_prim = default_prim(shell_path)
    world_prim = world_prim or shell_prim
    rel = lambda p: os.path.relpath(os.path.abspath(p), out_dir)  # noqa: E731
    lines = ['#usda 1.0', '(', '    defaultPrim = "%s"' % world_prim,
             '    doc = "World %s (ADR 0006): the shell plus the models of config/worlds/%s.yaml"'
             % (lay.name, lay.name),
             '    metersPerUnit = 1']
    renamed = world_prim == shell_prim and layout.world_name(lay, shell_prim) != shell_prim
    if renamed:  # a shared shell (its prim named after it): referenced under the layout's name
        world_prim = layout.world_name(lay, shell_prim)
        lines[2] = '    defaultPrim = "%s"' % world_prim
        lines += ['    upAxis = "Z"', ')', '',
                  'def "%s" (' % world_prim, '    prepend references = @%s@' % rel(shell_path), ')', '{']
    else:
        lines += ['    subLayers = [', '        @%s@' % rel(shell_path), '    ]', '    upAxis = "Z"', ')', '',
                  'over "%s"' % world_prim, '{']
    names = set()
    for m in lay.models:
        prim = prim_name(m['name'])
        if prim in names:
            raise ValueError('two layout models map to the prim name %r' % prim)
        names.add(prim)
        usd = model_usd(m['uri'], models_dir)
        rigid, convex, triangle, top = physics_prims(usd)
        if m['static']:
            overrides = static_overrides(rigid, convex)
        elif rigid:
            overrides = {}
        else:  # a static model placed dynamic: mass properties from its SDF
            try:
                overrides = dynamic_overrides(link_inertials(model_sdf(m['uri'], usd)), top, triangle)
            except (ValueError, OSError, RuntimeError, ET.ParseError) as e:
                raise ValueError('dynamic layout model %r: %s is static and cannot be made dynamic: %s'
                                 % (m['name'], usd, e))
        lines += model_prim(m, rel(usd), overrides) + ['']
    lines.append('}')
    os.makedirs(out_dir, exist_ok=True)
    with open(out_path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return out_path
