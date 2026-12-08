"""Fixes to the MJCF sdf2mjcf writes, applied by export_sim_formats.py to every file it converts.

Textures on boxes and planes: sdf2mjcf gives a textured material texuniform="true", which repeats the image once
per metre, so the 10 x 10 m floor tiles of a shell (4 boxes) show 100 small copies each. Gazebo and Isaac Sim
stretch the image once over the face. Materials used by a box or plane geom get texuniform="false" (one image per
face, with the material's texrepeat); mesh geoms use their own texture coordinates and are left alone.

Sky: a world's MJCF gets a flat skybox of the SDF's <scene><background> (export.sky), so the background has the
colour Gazebo shows (gamma-encoded, sky.displayed), not MuJoCo's black.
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


def process(path, sky=None):
    """Rewrite one MJCF in place; the materials changed. sky: the world's sky colour (r, g, b), None for a model."""
    path = Path(path)
    before = path.read_text()
    text, changed = stretch_primitive_textures(before)
    if sky is not None:
        text = set_sky(text, sky)
    if text != before:
        path.write_text(text)
    return changed
