#!/usr/bin/env python3
"""Measure models for the randomizers (needs trimesh; run it after adding or changing a model):

  measure_models.py objects [--write]              radius / size of every object of config/object_catalog.yaml
                                                   (any uri), and new ycb_* models added with category TODO
  measure_models.py surfaces <model>... [--write]  the flat places of furniture models where objects can stand ->
                                                   config/model_surfaces.yaml (entries with manual: true are kept, objects: false marks too)
  measure_models.py surfaces --layouts [--write]   the same for every static model the world layouts place

Without --write the result is only printed. Geometry is read from the collisions of the model SDF (boxes, cylinders,
spheres, meshes), the visuals when a model has none."""

import argparse
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import sdf_models  # noqa: E402
from sobits_sim_worlds.worldgen import catalog, surfaces  # noqa: E402

CELL = 0.02          # raster cell of the surface search (m)
HEADROOM = 0.12      # free height a surface needs above it (m)
MIN_SIDE = 0.12      # smallest side of a surface (m)
MIN_Z = 0.08         # lower flat places are feet and base plates, not surfaces (m)
MIN_AREA = 0.03      # smallest surface (m2)
MAX_CLEARANCE = 1.0  # clearance is only looked for this far up (m)
UP = 0.98            # z of the normal of a face that counts as flat
SLIVER = 0.25        # a surface smaller than this share of the largest one of its level is dropped
MAX_POINTS = 3_000_000  # sample points of one model at most


def _pose(text):
    v = [float(x) for x in (text or '').split()] + [0.0] * 6
    m = trimesh.transformations.euler_matrix(v[3], v[4], v[5], 'sxyz')
    m[:3, 3] = v[:3]
    return m


def _mesh_file(uri, sdf_path):
    uri = uri.strip()
    if uri.startswith('model://'):
        rel = uri[len('model://'):]
        for root in [sdf_path.parent.parent, *sdf_models.model_roots()]:
            if (Path(root) / rel).is_file():
                return Path(root) / rel
        raise FileNotFoundError(uri)
    if '/files/' in uri and uri.startswith('http'):  # a Fuel model names its own files by URL
        return sdf_path.parent / uri.split('/files/', 1)[1]
    return (sdf_path.parent / uri[len('file://'):] if uri.startswith('file://') else sdf_path.parent / uri)


def _geometry(geom, sdf_path):
    box, cyl, sph, mesh = (geom.find(k) for k in ('box', 'cylinder', 'sphere', 'mesh'))
    if box is not None:
        return trimesh.creation.box([float(x) for x in box.findtext('size').split()])
    if cyl is not None:
        return trimesh.creation.cylinder(float(cyl.findtext('radius')), float(cyl.findtext('length')), sections=48)
    if sph is not None:
        return trimesh.creation.icosphere(3, float(sph.findtext('radius')))
    if mesh is not None:
        path = _mesh_file(mesh.findtext('uri'), sdf_path)
        m = trimesh.load(path, force='mesh')
        m.apply_scale([float(x) for x in (mesh.findtext('scale') or '1 1 1').split()])
        if path.suffix.lower() == '.dae':  # Gazebo applies the COLLADA unit (<unit meter="0.01">); trimesh does not
            unit = re.search(r'<unit[^>]*\bmeter="([0-9.eE+-]+)"', path.read_text(errors='ignore'))
            m.apply_scale(float(unit.group(1)) if unit else 1.0)
        return m
    return None


def sdf_of(uri):
    """(SDF root element, the file's path) of any object uri: a model:// or fuel:// model, a primitive:// recipe, a
    simready:// or toxsam:// model that was built once for Gazebo (FileNotFoundError when it was not)."""
    from sobits_sim_worlds.importers import primitive, simready, toxsam
    if primitive.is_primitive(uri):
        text = primitive.model_sdf(primitive.parse_uri(uri))
        text = text if '<sdf' in text else '<sdf version="1.10">%s</sdf>' % text
        return ET.fromstring(text), Path('.')
    for importer in (simready, toxsam):
        if uri.startswith(importer.__name__.rsplit('.', 1)[1] + '://'):
            parsed = importer.parse_uri(uri)
            path = importer.sim_file('gz', parsed[0] if isinstance(parsed, tuple) else parsed)
            if not path.is_file():
                raise FileNotFoundError('%s is not built yet (%s)' % (uri, path))
            return ET.parse(path).getroot(), path
    path = Path(sdf_models.resolve_uri(uri, download=False))
    return ET.parse(path).getroot(), path


def model_parts(uri, kinds=('collision', 'visual')):
    """[(name, is_box, mesh in the model frame)] of the first kind of geometry the model has."""
    root, sdf_path = sdf_of(uri)
    model = root.find('model')
    for kind in kinds:
        parts = []
        for link in model.findall('link'):
            link_tf = _pose(link.findtext('pose'))
            for el in link.findall(kind):
                g = _geometry(el.find('geometry'), sdf_path)
                if g is None or not len(g.faces):
                    continue
                g.apply_transform(link_tf @ _pose(el.findtext('pose')))
                parts.append((el.get('name'), el.find('geometry/box') is not None, g))
        if parts:
            return parts
    raise RuntimeError('%s has no geometry' % uri)


def measure_object(uri):
    v = np.vstack([g.vertices for _n, _b, g in model_parts(uri)])
    out = {'radius': round(float(np.hypot(v[:, 0], v[:, 1]).max()), 3),
           'size': [round(float(d), 3) for d in v.max(axis=0) - v.min(axis=0)]}
    if abs(v[:, 2].min()) > 0.002:  # the model origin is not at its bottom
        out['bottom'] = round(float(v[:, 2].min()), 3)
    return out


def _largest_rectangle(free):
    """(area, row0, col0, rows, cols) of the largest all-True rectangle of a 2D bool array (histogram method)."""
    best = (0, 0, 0, 0, 0)
    heights = np.zeros(free.shape[1], dtype=int)
    for r in range(free.shape[0]):
        heights = np.where(free[r], heights + 1, 0)
        stack = []
        for c in range(free.shape[1] + 1):
            h = heights[c] if c < free.shape[1] else 0
            start = c
            while stack and stack[-1][1] >= h:
                start, sh = stack.pop()
                if sh * (c - start) > best[0]:
                    best = (sh * (c - start), r - sh + 1, start, sh, c - start)
            stack.append((start, h))
    return best


def find_surfaces(uri):
    """{name: {center, size, z, clearance?}} of the flat, upward, free rectangles of a model (model frame)."""
    parts = model_parts(uri)
    mesh = trimesh.util.concatenate([g for _n, _b, g in parts])
    lo, hi = mesh.bounds[0], mesh.bounds[1]
    shape = (int(np.ceil((hi[0] - lo[0]) / CELL)) + 1, int(np.ceil((hi[1] - lo[1]) / CELL)) + 1)
    per_cell = min(24.0, MAX_POINTS * CELL ** 2 / max(mesh.area, 0.01))  # sample points per raster cell
    pts, face = trimesh.sample.sample_surface(mesh, int(max(mesh.area, 0.01) * per_cell / CELL ** 2), seed=0)
    flat = mesh.face_normals[face][:, 2] > UP
    ij = np.floor((pts[:, :2] - lo[:2]) / CELL).astype(int)

    # levels: heights that hold enough flat area
    z_flat = np.round(pts[flat][:, 2] / 0.005) * 0.005
    levels = []
    for n, z in sorted(((n, z) for z, n in zip(*np.unique(z_flat, return_counts=True))), reverse=True):
        if n * CELL ** 2 / per_cell >= MIN_AREA and z >= MIN_Z and all(abs(z - other) > 0.012 for other in levels):
            levels.append(z)
    found = []
    for z in levels:
        at = flat & (np.abs(pts[:, 2] - z) < 0.008)
        above = (pts[:, 2] > z + 0.01) & (pts[:, 2] < z + HEADROOM)
        free = np.zeros(shape, dtype=bool)
        free[ij[at, 0], ij[at, 1]] = True
        free[ij[above, 0], ij[above, 1]] = False
        while True:
            area, r0, c0, nr, nc = _largest_rectangle(free)
            if area * CELL ** 2 < MIN_AREA or min(nr, nc) * CELL < MIN_SIDE:
                break
            free[r0:r0 + nr, c0:c0 + nc] = False
            x0, y0 = lo[0] + r0 * CELL, lo[1] + c0 * CELL
            inside = ((pts[:, 0] > x0) & (pts[:, 0] < x0 + nr * CELL) & (pts[:, 1] > y0) & (pts[:, 1] < y0 + nc * CELL)
                      & (pts[:, 2] > z + 0.01) & (pts[:, 2] < z + MAX_CLEARANCE))
            s = {'center': [round(float(x0 + nr * CELL / 2), 3), round(float(y0 + nc * CELL / 2), 3)],
                 'size': [round(float(nr * CELL), 3), round(float(nc * CELL), 3)], 'z': round(float(z), 3)}
            if inside.any():
                s['clearance'] = round(float(pts[inside][:, 2].min() - z), 3)
            found.append(s)

    # a sliver next to a much larger surface of the same level is the rim around it, not a place of its own
    def area(s):
        return s['size'][0] * s['size'][1]
    found = [s for s in found
             if area(s) >= SLIVER * max(area(o) for o in found if abs(o['z'] - s['z']) < 0.012)]
    # a flat collision the visual is not flat at is a box around something else (a plant, a TV)
    if any(el.tag == 'collision' for el in sdf_of(uri)[0].iter()):
        try:
            found = _seen_in_visual(uri, found)
        except Exception as exc:  # a visual mesh that cannot be read: the collisions decide alone
            print('  (%s: visual not checked: %s)' % (uri, str(exc)[:80]), file=sys.stderr)

    # names: the box collision a surface is the top of (top, plate1, ...), else top / level<n> from the floor up;
    # top is the highest one unless that is small next to the largest (a headboard is not the top of a bed)
    found.sort(key=lambda s: (round(s['z'] / 0.02), area(s)))  # of one level, the largest last
    largest = max((area(s) for s in found), default=0.0)
    out, used = {}, set()
    for n, s in enumerate(found, start=1):
        name, best = None, None
        for part, is_box, g in parts:  # the box whose top it is; of several, the one closest in size
            (bx0, by0, _), (bx1, by1, bz1) = g.bounds
            if (is_box and part not in ('collision', None) and abs(bz1 - s['z']) < 0.01
                    and bx0 <= s['center'][0] <= bx1 and by0 <= s['center'][1] <= by1):
                extra = abs((bx1 - bx0) * (by1 - by0) - s['size'][0] * s['size'][1])
                if best is None or extra < best:
                    name, best = part, extra
        if name is None:
            name = ('top' if s is found[-1] and 'top' not in used and area(s) >= SLIVER * largest
                    else 'level%d' % n)
        if name in used:
            name = next('%s_%d' % (name, k) for k in range(2, 99) if '%s_%d' % (name, k) not in used)
        used.add(name)
        out[name] = s
    return out


def _seen_in_visual(uri, found):
    """The surfaces whose rectangle is flat in the visual geometry too (at least half of it, within 3 cm)."""
    mesh = trimesh.util.concatenate([g for _n, _b, g in model_parts(uri, kinds=('visual',))])
    per_cell = min(24.0, MAX_POINTS * CELL ** 2 / max(mesh.area, 0.01))
    pts, face = trimesh.sample.sample_surface(mesh, int(max(mesh.area, 0.01) * per_cell / CELL ** 2), seed=0)
    pts = pts[mesh.face_normals[face][:, 2] > 0.9]
    kept = []
    for s in found:
        (cx, cy), (sx, sy) = s['center'], s['size']
        inside = ((np.abs(pts[:, 0] - cx) < sx / 2) & (np.abs(pts[:, 1] - cy) < sy / 2)
                  & (np.abs(pts[:, 2] - s['z']) < 0.03))
        cells = {(int((x - cx + sx / 2) / CELL), int((y - cy + sy / 2) / CELL)) for x, y in pts[inside][:, :2]}
        if len(cells) >= 0.5 * (sx / CELL) * (sy / CELL):
            kept.append(s)
    return kept


def _flow(d):
    return yaml.safe_dump(d, default_flow_style=True, width=1000).strip()


def cmd_objects(args):
    entries = catalog.load()
    for uri in catalog.discover_ycb_uris():
        entries.setdefault(uri[len('model://'):], {'category': 'TODO'})
    lines = [catalog.HEADER]
    for name in sorted(entries, key=lambda n: ('://' in n, n)):
        e = dict(entries[name])
        try:
            e = {**{k: v for k, v in e.items() if k not in ('radius', 'size', 'bottom')},
                 **measure_object(catalog.uri_of(name))}
        except FileNotFoundError as exc:  # a simready / toxsam model not built here: its values are kept
            print('%s: not measured, %s' % (name, exc), file=sys.stderr)
        e = {'category': e.pop('category', 'TODO'), **e}
        lines.append('%s: %s' % ('"%s"' % name if '://' in name else name, _flow(e)))
    text = '\n'.join(lines) + '\n'
    if args.write:
        catalog.FILE.write_text(text)
        print('wrote %s (%d objects)' % (catalog.FILE, len(entries)))
    else:
        print(text)


def cmd_surfaces(args):
    from sobits_sim_worlds.worldgen import compose, layout
    uris = {}
    if args.layouts:
        for name in layout.names():
            for m in layout.load(name).static:
                if compose.model_name(m['uri']):
                    uris[compose.model_name(m['uri'])] = m['uri']
    for m in args.models:
        uri = m if '://' in m else 'model://' + m
        uris[compose.model_name(uri)] = uri
    entries = surfaces.load()
    for name, uri in sorted(uris.items()):
        if (entries.get(name) or {}).get('manual'):
            print('%s: manual, kept' % name)
            continue
        try:
            # the surfaces are found again; objects: false is policy, not geometry, and stays
            entries[name] = {'surfaces': find_surfaces(uri),
                             **({'objects': False} if (entries.get(name) or {}).get('objects') is False else {})}
        except Exception as exc:  # a mesh trimesh cannot read
            print('%s: FAILED %s' % (name, exc), flush=True)
            continue
        print('%s: %s' % (name, ', '.join('%s %.2fx%.2f @%.2f' % (k, *s['size'], s['z'])
                                           for k, s in entries[name]['surfaces'].items()) or 'no surface'), flush=True)
    if args.write:
        surfaces.FILE.write_text(surfaces.dump(entries))
        print('wrote %s (%d models)' % (surfaces.FILE, len(entries)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    o = sub.add_parser('objects')
    o.add_argument('--write', action='store_true')
    s = sub.add_parser('surfaces')
    s.add_argument('models', nargs='*', help='model names or uris')
    s.add_argument('--layouts', action='store_true', help='every static model of the world layouts')
    s.add_argument('--write', action='store_true')
    args = ap.parse_args()
    {'objects': cmd_objects, 'surfaces': cmd_surfaces}[args.cmd](args)


if __name__ == '__main__':
    main()
