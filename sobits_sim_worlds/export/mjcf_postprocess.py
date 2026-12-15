"""Fixes to the MJCF sdf2mjcf writes, applied by export_sim_formats.py to every file it converts.

Textures on boxes and planes: sdf2mjcf gives a textured material texuniform="true", which repeats the image once
per metre, so the 10 x 10 m floor tiles of a shell (4 boxes) show 100 small copies each. Gazebo and Isaac Sim
stretch the image once over the face. Materials used by a box or plane geom get texuniform="false" (one image per
face, with the material's texrepeat); mesh geoms use their own texture coordinates and are left alone.

Sky: a world's MJCF gets a flat skybox of the SDF's <scene><background> (export.sky), so the background has the
colour Gazebo shows (gamma-encoded, sky.displayed), not MuJoCo's black.

Floor friction: a floor contact gets the lower of the two frictions, as in Gazebo and Isaac Sim, where MuJoCo takes the
higher one. The floor geom (world_common.xacro's ground_plane) gets priority 1, a collider below the floor's friction
priority 2 (MuJoCo then uses the higher-priority geom's friction and condim).

Floor shape: sdf2mjcf writes the SDF's floor plane as a 1 cm box; a falling object passes its midline in one step and
is pushed out below (a dropped can fell through). The floor geom becomes an infinite plane at its top, as in Gazebo
(SDF plane) and Isaac Sim (export.usd_postprocess).

Rolling friction: a free object's colliders (a body with a free joint and its children) get condim 6 and rolling
friction ROLLING_FRICTION; with one contact point a can resting on a shelf kept wobbling (~0.5 deg at ~20 Hz) and crept
off (Isaac Sim: still). Sliding and torsional friction are kept; a floor contact of priority 1 keeps the floor's condim 3.

Lights: MuJoCo's renderer drops point lights while a directional light is on (the default headlight is one), and
sdf2mjcf writes an SDF point light as a narrow downward spot, so a world was lit by the headlight alone. An SDF point
light becomes a 90 deg spot (ceiling lights shine down) at ROOM_LIGHT_GAIN of its colour, and the headlight gives only
AMBIENT_GAIN x the SDF's <scene><ambient> (Gazebo's camera has no light); a shell's own <sobits:mujoco> <visual> wins.
"""
import re
from pathlib import Path

_GEOM = re.compile(r'<geom\b[^>]*>')
_ATTR = r'\b%s="([^"]*)"'


def stretch_primitive_textures(text):
    """(new text, names of the materials changed)."""
    names = set()
    for geom in _GEOM.findall(text):
        kind = re.search(_ATTR % 'type', geom)
        material = re.search(_ATTR % 'material', geom)
        if material and kind and kind.group(1) in ('box', 'plane'):
            names.add(material.group(1))
    changed = []

    def fix(match):
        tag = match.group(0)
        name = re.search(_ATTR % 'name', tag)
        if name and name.group(1) in names and 'texuniform="true"' in tag:
            changed.append(name.group(1))
            return tag.replace('texuniform="true"', 'texuniform="false"')
        return tag

    return re.sub(r'<material\b[^>]*>', fix, text), changed


SKY = 'sky'
_SKYBOX = re.compile(r'[ \t]*<texture\b[^>]*\btype="skybox"[^>]*>\n?')


def set_sky(text, rgb):
    """text with one flat skybox that shows the sky colour rgb (a <scene><background>) as Gazebo shows it
    (sky.displayed); any skybox it had is replaced."""
    from sobits_sim_worlds.export.sky import displayed
    c = ' '.join('%g' % v for v in displayed(rgb))
    sky = ('    <texture name="%s" type="skybox" builtin="flat" rgb1="%s" rgb2="%s" mark="none" width="32" height="192"/>\n'
           % (SKY, c, c))
    text = _SKYBOX.sub('', text)
    if '<asset>' in text:
        return text.replace('<asset>\n', '<asset>\n' + sky, 1)
    return text.replace('<worldbody>', '<asset>\n%s  </asset>\n  <worldbody>' % sky, 1)


MUJOCO_NS = 'https://github.com/TeamSOBITS/sobits_sim_worlds/mujoco'  # xmlns:sobits of a shell's <sobits:mujoco>
OPTION_ATTRIBUTES = 'option attributes'  # a set_mujoco element merged into <option>, its other attributes kept


# A world without <sobits:mujoco> follows the robot exports (urdf2usd_ros mjcf_export: multiccd off); with it on, a
# wide wheel scrubs on the box floor (SOBIT LIGHT turned in place at about half the commanded rate). Elliptic friction
# cones, impratio 10, as MuJoCo's docs advise for grasping: on the pyramidal default a pinched can crept out (SOBIT LIGHT).
# Timestep: the SDF's physics step (export.step, Gazebo's and Isaac Sim's) / MUJOCO_SUBSTEPS; at 4 ms or 2 ms the stiff
# finger contacts shook a held can loose (SOBIT HOME: 0/4 at 4 ms, 1 ms holds a fixed can 4/4).
MUJOCO_SUBSTEPS = 4
DEFAULT_MUJOCO = [('flag', '<flag multiccd="disable" />'), (OPTION_ATTRIBUTES, 'cone="elliptic" impratio="10"')]

FLOOR = 'ground_plane'  # world_common.xacro's floor collision
FLOOR_MU = 1.0  # its friction (floor_mu)


def priority_of(mu):
    """MuJoCo geom priority for a collider of sliding friction mu: 2 below the floor's, so it wins a floor contact."""
    return 2 if float(mu) < FLOOR_MU else None


def floor_plane(text):
    """text with the floor box (sdf2mjcf's form of the SDF plane) as an infinite plane at the box's top face."""
    def fix(m):
        tag = m.group(0)
        if not re.search(r'\bname="%s"' % FLOOR, tag) or not re.search(r'\btype="box"', tag):
            return tag
        size = re.search(_ATTR % 'size', tag)
        top = float(size.group(1).split()[2]) if size else 0.0
        pos = re.search(_ATTR % 'pos', tag)
        x, y, z = [float(v) for v in pos.group(1).split()] if pos else (0.0, 0.0, 0.0)
        tag = re.sub(r'\s+(pos|size|quat)="[^"]*"', '', tag).replace('type="box"', 'type="plane"')
        return re.sub(r'(\s*/?>)$', ' size="0 0 1" pos="%g %g %g"\\1' % (x, y, z + top), tag)
    return _GEOM.sub(fix, text)


def floor_priority(text):
    """text with the floor geom at priority 1 and every collider below the floor's friction at priority 2."""
    def fix(m):
        tag = m.group(0)
        if re.search(r'\bcontype="0"', tag) and re.search(r'\bconaffinity="0"', tag):
            return tag
        friction = re.search(r'\bfriction="([^"]*)"', tag)
        mu = friction.group(1).split()[0] if friction else 1
        level = 1 if re.search(r'\bname="%s"' % FLOOR, tag) else priority_of(mu)
        if level is None:
            return tag
        tag = re.sub(r'\s+priority="[^"]*"', '', tag)
        return re.sub(r'(\s*/?>)$', ' priority="%d"\\1' % level, tag)
    return re.sub(r'<geom\b[^>]*>', fix, text)


def mujoco_of(sdf_path):
    """[(tag, XML text)] of the MJCF <option> / <visual> / <flag> a world SDF sets in <sobits:mujoco> (sdf2mjcf exports
    only gravity: a shell whose physics were tuned in MuJoCo, real2sim_infra, carries its solver and render settings,
    complete); DEFAULT_MUJOCO for a world without it, at the SDF's physics step / MUJOCO_SUBSTEPS."""
    import xml.etree.ElementTree as ET
    from sobits_sim_worlds.export.step import step_of
    try:
        node = ET.parse(sdf_path).getroot().find('.//{%s}mujoco' % MUJOCO_NS)
    except (OSError, ET.ParseError):
        return []
    if node is None:
        step = step_of(sdf_path)
        return [(tag, 'timestep="%g" %s' % (step / MUJOCO_SUBSTEPS, xml) if step and tag == OPTION_ATTRIBUTES else xml)
                for tag, xml in DEFAULT_MUJOCO]
    out = []
    for child in node:
        for e in child.iter():
            e.tag = e.tag.split('}')[-1]
        ET.indent(child, space='  ', level=1)
        child.tail = None
        out.append((child.tag, ET.tostring(child, encoding='unicode')))
    return out


def set_mujoco(text, elements):
    """text with each (tag, xml) of elements replacing the MJCF's own <tag> (or added after <compiler>); a <flag> goes
    inside <option>, as MJCF wants it; OPTION_ATTRIBUTES ('a="1" b="2"') are set on <option>, the rest kept."""
    def option(text):
        if not re.search(r'<option\b', text):
            text = re.sub(r'(<compiler\b[^>]*>\n)', lambda m: m.group(1) + '  <option/>\n', text, count=1)
        return text

    merged = (OPTION_ATTRIBUTES, 'flag')
    for tag, xml in sorted(elements, key=lambda e: e[0] in merged):  # a new <option> first: it would drop them
        if tag == OPTION_ATTRIBUTES:
            text = option(text)
            for name, value in reversed(re.findall(r'([\w-]+)="([^"]*)"', xml)):  # each goes first
                text = re.sub(r'(<option\b[^>]*?)\s+%s="[^"]*"' % name, r'\1', text, count=1)
                text = re.sub(r'<option\b', '<option %s="%s"' % (name, value), text, count=1)
            continue
        if tag == 'flag':
            text = re.sub(r'[ \t]*<flag\b[^>]*/>\n?', '', text, count=1)
            text = option(text)
            text = re.sub(r'<option\b([^>]*?)\s*/>', r'<option\1>\n  </option>', text, count=1)
            text = re.sub(r'(<option\b[^>]*>\n)', lambda m: m.group(1) + '    ' + xml + '\n', text, count=1)
            continue
        text = re.sub(r'[ \t]*<%s\b[^>]*/>\n?|[ \t]*<%s\b[^>]*>.*?</%s>\n?' % (tag, tag, tag), '', text, count=1,
                      flags=re.S)
        text = re.sub(r'(<compiler\b[^>]*>\n)', lambda m: m.group(1) + '  ' + xml + '\n', text, count=1)
    return text


# Fitted to Gazebo's render of the closed rcw2026_arena (experiments/2026-12-10_quest_hand_retarget, 2026-12-14): MuJoCo
# shades linearly, Gazebo tone-maps; less light and more ambient keep a wall near a light from clipping white.
ROOM_LIGHT_GAIN = 0.2
AMBIENT_GAIN = 1.5
SDF_AMBIENT = (0.4, 0.4, 0.4)  # SDF's <scene><ambient> default


def lights_of(sdf_path):
    """(ambient (r, g, b), {point light name: (diffuse, specular)}) of a world SDF; (None, {}) if it cannot be read."""
    import xml.etree.ElementTree as ET
    try:
        root = ET.parse(sdf_path).getroot()
    except (OSError, ET.ParseError):
        return None, {}
    rgb = lambda e, default: tuple(float(v) for v in e.text.split()[:3]) if e is not None and e.text else default
    ambient = rgb(root.find('.//scene/ambient'), SDF_AMBIENT)
    points = {l.get('name'): (rgb(l.find('diffuse'), (1.0, 1.0, 1.0)), rgb(l.find('specular'), (0.1, 0.1, 0.1)))
              for l in root.iter('light') if l.get('type') == 'point'}
    return ambient, points


def set_lights(text, ambient, points):
    """text with each SDF point light (points: lights_of) a 90 deg spot at ROOM_LIGHT_GAIN of its SDF colour, and an
    ambient-only headlight of AMBIENT_GAIN x ambient (r, g, b) as its <visual> (a world's own <visual> replaces it)."""
    fmt = lambda c: ' '.join('%g' % round(ROOM_LIGHT_GAIN * v, 4) for v in c)

    def fix(m):
        tag = m.group(0)
        name = re.search(_ATTR % 'name', tag)
        if not name or name.group(1) not in points:
            return tag
        diffuse, specular = points[name.group(1)]
        tag = re.sub(r'\s+(cutoff|exponent|diffuse|specular)="[^"]*"', '', tag)
        attrs = ' cutoff="90" exponent="0" diffuse="%s" specular="%s"' % (fmt(diffuse), fmt(specular))
        return re.sub(r'(\s*/?>)$', lambda e: attrs + e.group(1), tag)

    text = re.sub(r'<light\b[^>]*>', fix, text)
    a = ' '.join('%g' % round(AMBIENT_GAIN * v, 4) for v in ambient)
    head = '<visual>\n    <headlight ambient="%s" diffuse="0 0 0" specular="0 0 0" />\n  </visual>' % a
    return set_mujoco(text, [('visual', head)])


ROLLING_FRICTION = 0.001  # m


def rolling_friction(text):
    """text with condim 6 and rolling friction ROLLING_FRICTION on the colliders of free bodies (and their children)."""
    import xml.etree.ElementTree as ET
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return text
    parent = {c: p for p in root.iter() for c in p}

    def free(e):
        while e is not None:
            if e.tag == 'body' and any(c.tag == 'freejoint' or (c.tag == 'joint' and c.get('type') == 'free')
                                       for c in e):
                return True
            e = parent.get(e)
        return False
    marks = [free(g) for g in root.iter('geom')]
    if len(marks) != len(_GEOM.findall(text)):  # a <geom in a comment: leave the file alone
        return text
    it = iter(marks)

    def fix(m):
        tag = m.group(0)
        if not next(it) or (re.search(r'\bcontype="0"', tag) and re.search(r'\bconaffinity="0"', tag)):
            return tag
        f = re.search(_ATTR % 'friction', tag)
        mu = (f.group(1).split() if f else []) + ['1', '0.005', '0.0001'][len(f.group(1).split()) if f else 0:]
        mu[2] = '%g' % max(float(mu[2]), ROLLING_FRICTION)
        tag = re.sub(r'\s+(friction|condim)="[^"]*"', '', tag)
        return re.sub(r'(\s*/?>)$', ' friction="%s" condim="6"\\1' % ' '.join(mu[:3]), tag)
    return _GEOM.sub(fix, text)


def process(path, sky=None, mujoco=(), lights=None):
    """Rewrite one MJCF in place; the materials changed. sky: the world's sky colour (r, g, b), None for a model;
    mujoco: the world's <option> / <visual> (mujoco_of); lights: the world's lights_of, None for a model."""
    path = Path(path)
    before = path.read_text()
    text, changed = stretch_primitive_textures(before)
    if sky is not None:
        text = set_sky(text, sky)
    if lights is not None and lights[0] is not None:
        text = set_lights(text, *lights)
    text = set_mujoco(text, mujoco)
    text = floor_plane(text)
    text = floor_priority(text)
    text = rolling_friction(text)
    if text != before:
        path.write_text(text)
    return changed
