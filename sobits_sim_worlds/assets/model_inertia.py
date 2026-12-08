"""Mass properties of the Gazebo models in models/: check each dynamic link's <inertial> and compute one from the
link's collision geometry (scripts/check_model_assets.py, scripts/fix_model_inertia.py).

Errors: a dynamic link without a mass, a mass without an <inertia> (sdformat then assumes 1 kg m^2 on every axis),
or an inertia no body can have (assets.mass_properties.impossible). Warnings: inertia or centre of mass off from the
collision geometry at the link's mass (assets.mass_properties.deviations); soft or hollow objects may be right to
differ. Static models and links fixed to the world are skipped. Reading mesh files needs trimesh (and pycollada for
.dae); without it only box / cylinder / sphere collisions count.
"""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from sobits_sim_worlds.assets import mass_properties as mp
from sobits_sim_worlds.geometry import parse_pose

DEFAULT_MESH_NOTE = 'mesh not read (trimesh not installed)'


# -------------------------------------------------------------------------------------------------- SDF reading

def pose(text):
    """(rotation 3x3, translation) of an SDF <pose> 'x y z roll pitch yaw'."""
    x, y, z, r, p, w = parse_pose(text)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    rot = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                    [-sp, cp * sr, cp * cr]])
    return rot, np.array([x, y, z])


def _resolve(uri, model_dir):
    uri = uri.strip()
    if uri.startswith('model://'):
        name, rest = uri[len('model://'):].split('/', 1)
        return Path(model_dir).parent / name / rest
    if uri.startswith('file://'):
        return Path(uri[len('file://'):])
    return Path(model_dir) / uri


def _box(size):
    pts = (np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]]) - 0.5)
    pts = pts * size
    faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (0, 4, 7, 3), (1, 2, 6, 5)]
    return np.array([pts[[f[0], f[k], f[k + 1]]] for f in faces for k in (1, 2)])


def _revolved(profile, sections=64):
    """Closed triangle mesh of a profile [(r, z), ...] (bottom to top, r = 0 at both ends) revolved about z."""
    a = np.linspace(0, 2 * np.pi, sections, endpoint=False)
    ring = lambda r, z: np.stack([r * np.cos(a), r * np.sin(a), np.full_like(a, z)], 1)  # noqa: E731
    tris = []
    for (r0, z0), (r1, z1) in zip(profile[:-1], profile[1:]):
        p, q = ring(r0, z0), ring(r1, z1)
        for i in range(sections):
            j = (i + 1) % sections
            if r0 > 0:
                tris.append([p[i], p[j], q[j]] if r1 > 0 else [p[i], p[j], q[i]])
            if r1 > 0:
                tris.append([p[i], q[j], q[i]])
    return np.array(tris)


def _sphere_profile(radius, z0=0.0, n=32, upper=True, lower=True):
    t = np.linspace(-np.pi / 2 if lower else 0, np.pi / 2 if upper else 0, n)
    return [(radius * math.cos(v) if abs(math.cos(v)) > 1e-12 else 0.0, z0 + radius * math.sin(v)) for v in t]


def geometry(geom, model_dir):
    """(triangles in the geometry frame or None, note)."""
    if geom.find('box') is not None:
        return _box([float(v) for v in geom.findtext('box/size').split()]), None
    if geom.find('cylinder') is not None:
        r, h = float(geom.findtext('cylinder/radius')), float(geom.findtext('cylinder/length'))
        return _revolved([(0, -h / 2), (r, -h / 2), (r, h / 2), (0, h / 2)]), None
    if geom.find('sphere') is not None:
        return _revolved(_sphere_profile(float(geom.findtext('sphere/radius')))), None
    if geom.find('capsule') is not None:
        r, h = float(geom.findtext('capsule/radius')), float(geom.findtext('capsule/length'))
        prof = _sphere_profile(r, -h / 2, upper=False) + _sphere_profile(r, h / 2, lower=False)
        return _revolved(prof), None
    mesh = geom.find('mesh')
    if mesh is not None:
        try:
            import trimesh
        except ImportError:
            return None, DEFAULT_MESH_NOTE
        path = _resolve(mesh.findtext('uri'), model_dir)
        if not path.exists():
            return None, 'missing mesh %s' % path.name
        loaded = trimesh.load(str(path), force='mesh')
        tri = np.asarray(loaded.triangles, float)
        scale = mesh.findtext('scale')
        if scale:
            s = np.array([float(v) for v in scale.split()])
            tri = tri * s
            if np.prod(s) < 0:
                tri = tri[:, [0, 2, 1]]
        return tri, None
    return None, 'no solid geometry (%s)' % ', '.join(c.tag for c in geom)


def links(sdf_path):
    """(model element, static, [(link element, fixed to the world)]) of a model.sdf."""
    model = ET.parse(sdf_path).getroot().find('model')
    static = (model.findtext('static') or 'false').strip() == 'true'
    world_fixed = {j.findtext('child', '').strip() for j in model.findall('joint')
                   if j.get('type') == 'fixed' and j.findtext('parent', '').strip() == 'world'}
    return model, static, [(link, link.get('name') in world_fixed) for link in model.findall('link')]


def authored(link):
    """(MassProperties in the link frame or None, error or None)."""
    inertial = link.find('inertial')
    if inertial is None or inertial.find('mass') is None:
        return None, 'no <inertial> mass (sdformat: 1 kg, 1 kg m^2 on every axis)'
    mass = float(inertial.findtext('mass'))
    tensor = inertial.find('inertia')
    if tensor is None:
        return None, 'mass %.3g kg without <inertia> (sdformat: 1 kg m^2 on every axis)' % mass
    g = {k: float(tensor.findtext(k, '0')) for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz')}
    local = np.array([[g['ixx'], g['ixy'], g['ixz']], [g['ixy'], g['iyy'], g['iyz']], [g['ixz'], g['iyz'], g['izz']]])
    rot, com = pose(inertial.findtext('pose'))
    return mp.MassProperties(mass, com, rot @ local @ rot.T), None


def geometric(link, model_dir, mass):
    """(MassProperties of the link's collisions at mass or None, their vertices, notes)."""
    parts, notes = [], []
    for col in link.findall('collision'):
        tri, note = geometry(col.find('geometry'), model_dir)
        if tri is None:
            notes.append('collision %s: %s' % (col.get('name'), note))
            continue
        rot, pos = pose(col.findtext('pose'))
        parts.append(tri @ rot.T + pos)
    if not parts:
        return None, None, notes or ['no collision']
    props, hulls = mp.from_parts(parts, mass)
    if hulls:
        notes.append('%d open collision mesh(es) counted as convex hull' % hulls)
    return props, np.concatenate([p.reshape(-1, 3) for p in parts]), notes


def model_problems(sdf_path):
    """[(link, 'error' | 'warning', message)] of one model.sdf."""
    out = []
    _, static, items = links(sdf_path)
    if static:
        return out
    for link, fixed in items:
        if fixed:
            continue
        name = link.get('name')
        props, error = authored(link)
        if error:
            out.append((name, 'error', error))
            continue
        comp, points, notes = geometric(link, Path(sdf_path).parent, props.mass)
        out += [(name, 'error', r) for r in mp.impossible(props, points)]
        if comp is not None:
            out += [(name, 'warning', r) for r in mp.deviations(props, comp, points)]
    return out


# -------------------------------------------------------------------------------------------------- SDF writing

def inertial_xml(props, indent='      ', step='  '):
    """An <inertial> block (centre of mass as its pose, full tensor in the link axes)."""
    i = props.inertia
    pad, pad2 = indent + step, indent + step * 2
    lines = [indent + '<inertial>',
             pad + '<pose>%s 0 0 0</pose>' % ' '.join('%.6g' % (v if abs(v) > 1e-12 else 0) for v in props.com),
             pad + '<mass>%.6g</mass>' % props.mass,
             pad + '<inertia>']
    for tag, v in (('ixx', i[0, 0]), ('ixy', i[0, 1]), ('ixz', i[0, 2]), ('iyy', i[1, 1]), ('iyz', i[1, 2]),
                   ('izz', i[2, 2])):
        lines.append(pad2 + '<%s>%.6g</%s>' % (tag, v if abs(v) > 1e-12 * max(1, abs(i).max()) else 0, tag))
    lines += [pad + '</inertia>', indent + '</inertial>']
    return '\n'.join(lines)


def set_inertial(text, link_name, props):
    """model.sdf text with the <inertial> of link_name replaced (or added after its <pose>, else after <link>)."""
    m = re.search(r'(?s)(<link\s+name\s*=\s*["\']%s["\'][^>]*>)(.*?)(</link>)' % re.escape(link_name), text)
    if m is None:
        raise ValueError('no link %s' % link_name)
    body = m.group(2)
    indent = re.search(r'\n([ \t]*)<', body)
    indent = indent.group(1) if indent else '      '
    block = inertial_xml(props, indent)
    old = re.search(r'(?s)[ \t]*<inertial\b.*?</inertial>', body)
    if old:
        body = body[:old.start()] + block + body[old.end():]
    else:
        anchor = re.search(r'(?s)[ \t]*<pose\b[^>]*>.*?</pose>[^\n]*\n', body)
        at = anchor.end() if anchor and anchor.start() < 200 else (body.index('\n') + 1 if '\n' in body else 0)
        body = body[:at] + block + '\n' + body[at:]
    return text[:m.start(2)] + body + text[m.end(2):]


def set_static(text):
    """model.sdf text with the model made static."""
    if re.search(r'<static>\s*(true|1)\s*</static>', text):
        return text
    if re.search(r'<static>[^<]*</static>', text):
        return re.sub(r'<static>[^<]*</static>', '<static>true</static>', text, count=1)
    m = re.search(r'(?m)^([ \t]*)(<model\b[^>]*>)[^\n]*\n([ \t]*)', text)
    return text[:m.end(2)] + '\n' + m.group(3) + '<static>true</static>' + text[m.end(2):]


def fixed_text(sdf_path, mass_for=None, only=None):
    """(new model.sdf text, [(link, what was done)]) with the <inertial> of the checked dynamic links (only: those
    names) computed from their collisions at their mass. mass_for maps a link without a mass to the mass to use;
    links whose collisions cannot be read are left alone."""
    text = Path(sdf_path).read_text()
    done = []
    _, static, items = links(sdf_path)
    if static:
        return text, done
    for link, fixed in items:
        if fixed:
            continue
        name = link.get('name')
        if only is not None and name not in only:
            continue
        inertial = link.find('inertial')
        mass = float(inertial.findtext('mass')) if inertial is not None and inertial.find('mass') is not None else None
        mass = mass or (mass_for or {}).get(name)
        if not mass:
            done.append((name, 'skipped: no mass'))
            continue
        comp, _, notes = geometric(link, Path(sdf_path).parent, mass)
        if comp is None:
            done.append((name, 'skipped: %s' % '; '.join(notes)))
            continue
        text = set_inertial(text, name, comp)
        extra = ' (%s)' % '; '.join(notes) if notes else ''
        done.append((name, 'inertial from collision at %.3g kg%s' % (mass, extra)))
    return text, done
