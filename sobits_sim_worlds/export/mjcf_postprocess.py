"""Fixes to the MJCF sdf2mjcf writes, applied by export_sim_formats.py to every file it converts.

Textures on boxes and planes: sdf2mjcf gives a textured material texuniform="true", which repeats the image once
per metre, so the 10 x 10 m floor tiles of a shell (4 boxes) show 100 small copies each. Gazebo and Isaac Sim
stretch the image once over the face. Materials used by a box or plane geom get texuniform="false" (one image per
face, with the material's texrepeat); mesh geoms use their own texture coordinates and are left alone.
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


def process(path):
    """Rewrite one MJCF in place; the materials changed (empty: the file is untouched)."""
    path = Path(path)
    text, changed = stretch_primitive_textures(path.read_text())
    if changed:
        path.write_text(text)
    return changed
