"""Isaac Sim world of a layout (ADR 0006): a small USD layer over the exported shell USD (standard library only).

  compose(layout.load('rcw2026_arena'), 'export/usd/shells/rcw2026_arena.usda', 'export/usd/rcw2026_arena.usda')

The layer sublayers the shell (walls, floor, doors, lights, physics scene) and adds one Xform per layout model that
references the model's exported USD (<models_dir>/<m>/<m>.usda, or a simready:// / toxsam:// uri built on first
use) at the layout pose, written the way gz-usd sdf2usd writes an <include> (translate + rotateXYZ in degrees, the
SDF name in customData). A static model placed from a dynamic model's USD gets its RigidBodyAPI / MassAPI deleted,
as sdf2usd exports a static include. Paths are relative to the output file.
"""
import math
import os
import re

from sobits_sim_worlds.importers import simready, toxsam

STATIC_DELETES = ('PhysicsRigidBodyAPI', 'PhysicsMassAPI', 'PhysxRigidBodyAPI')


def prim_name(name):
    """A valid USD prim name, as sdf2usd makes it (anything but letters, digits and _ becomes _)."""
    out = re.sub(r'[^A-Za-z0-9_]', '_', name)
    return '_' + out if out[:1].isdigit() else out


def model_usd(uri, models_dir):
    """Absolute path of the USD a layout uri places."""
    for importer, match in ((simready, simready.is_simready), (toxsam, toxsam.is_toxsam)):
        if match(uri):
            return str(importer.ensure(uri, 'isaac', os.path.dirname(os.path.abspath(models_dir))))
    if not uri.startswith('model://'):
        raise ValueError('unsupported uri %r' % uri)
    m = uri[len('model://'):].strip('/')
    return os.path.join(os.path.abspath(models_dir), m, m + '.usda')


def rigid_body_prims(usd_path):
    """Relative paths (below the default prim) of the prims of a model USD that apply PhysicsRigidBodyAPI.

    A text scan of the exported .usda (gz-usd writes one Xform per link, the API on the link)."""
    text = open(usd_path).read()
    stack, out = [], []
    for line in text.splitlines():
        m = re.match(r'(\s*)(?:def|over)\s+(?:\w+\s+)?"([^"]+)"', line)
        if m:
            depth = len(m.group(1)) // 4
            del stack[depth:]
            stack.append(m.group(2))
        elif 'PhysicsRigidBodyAPI' in line and 'apiSchemas' in line and len(stack) > 1:
            out.append('/'.join(stack[1:]))
    return out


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


def _over_tree(path, body, indent):
    """Nested `over` prims for a relative prim path, with body inside the innermost."""
    parts = path.split('/')
    lines = []
    for i, p in enumerate(parts):
        lines.append('%s%sover "%s"' % (indent, '    ' * i, p))
        lines.append('%s%s{' % (indent, '    ' * i))
    lines += ['%s%s%s' % (indent, '    ' * len(parts), b) for b in body]
    for i in reversed(range(len(parts))):
        lines.append('%s%s}' % (indent, '    ' * i))
    return lines


def model_prim(m, ref, own_rigid):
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
    if m['static']:
        for path in own_rigid:
            lines.append('')
            lines += _over_tree(path, ['delete apiSchemas = [%s]' % ', '.join('"%s"' % s for s in STATIC_DELETES)],
                                '        ')
    lines.append('    }')
    return lines


def compose(lay, shell_path, out_path, models_dir=None, world_prim=None):
    """Write the Isaac Sim world layer of layout `lay` to out_path; returns out_path.

    shell_path: the shell's exported USD; models_dir: <asset root>/usd/models (default: next to the shell's usd/);
    world_prim: the prim the models go under (default: the shell's defaultPrim, the SDF world name)."""
    out_dir = os.path.dirname(os.path.abspath(out_path))
    models_dir = models_dir or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(shell_path))), 'models')
    world_prim = world_prim or default_prim(shell_path)
    rel = lambda p: os.path.relpath(os.path.abspath(p), out_dir)  # noqa: E731
    lines = ['#usda 1.0', '(',
             '    defaultPrim = "%s"' % world_prim,
             '    doc = "World %s (ADR 0006): the shell plus the models of config/worlds/%s.yaml"'
             % (lay.name, lay.name),
             '    metersPerUnit = 1',
             '    subLayers = [',
             '        @%s@' % rel(shell_path),
             '    ]',
             '    upAxis = "Z"',
             ')', '',
             'over "%s"' % world_prim, '{']
    names = set()
    for m in lay.models:
        prim = prim_name(m['name'])
        if prim in names:
            raise ValueError('two layout models map to the prim name %r' % prim)
        names.add(prim)
        usd = model_usd(m['uri'], models_dir)
        own_rigid = rigid_body_prims(usd)
        if not m['static'] and not own_rigid:
            raise ValueError('dynamic layout model %r: %s has no rigid body (a static model)' % (m['name'], usd))
        own_rigid = own_rigid if m['static'] else []
        lines += model_prim(m, rel(usd), own_rigid) + ['']
    lines.append('}')
    os.makedirs(out_dir, exist_ok=True)
    with open(out_path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return out_path
