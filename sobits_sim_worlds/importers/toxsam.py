"""Import 3D models listed by ToxSam/open-source-3D-assets as Gazebo models in models/ (ADR 0005).

ToxSam's repository is an index, not a file host: data/projects.json lists the collections with their licence,
data/assets/<project>.json lists each collection's assets, and the GLB files live in another repository
(ToxSam/cc0-models-Polygonal-Mind for every collection today). Both repositories are read at pinned commits.

One import:
  1. licence: the collection's licence (ToxSam records it per collection, not per asset) decides the registry
     licence and the Hugging Face repo: CC0 / CC-BY go public, anything else (non-commercial, unknown) private.
  2. scale: the meshes are game props with no fixed scale (avatar-show's jar is 0.41 m tall, its desk bin 0.77 m),
     so the real size is required: --height, --length or --scale. The GLB is turned Z-up (glTF is Y-up) and
     scaled; the result must lie in the typical size range of the asset's ToxSam type, else the import stops
     (--force overrides), which catches a wrong axis or unit.
  3. frame: the model origin is the bottom centre of the scaled mesh, so a pose z is the surface it stands on.
  4. collision: CoACD splits the mesh into convex parts (meshes/collision/*.obj); each is one <collision> with
     optimization convex_hull, which Gazebo, sdf2usd (convex decomposition of a dynamic mesh) and sdf2mjcf take
     as they are.
  5. inertia: centre of mass and inertia of those parts at the given mass, uniform density (a static model has
     no inertial).
  6. registry: an entry in config/model_assets.yaml (source toxsam, url pinned to the commit, confirmed: false
     until someone has looked at the model).
The visual is the unmodified GLB with a <scale> and a pose. Needs numpy, scipy, trimesh and coacd (convex hull of
the whole mesh without it).
"""
import json
import math
import shutil
import urllib.request
from pathlib import Path

import numpy as np

from sobits_sim_worlds.assets import layout
from sobits_sim_worlds.assets import mass_properties as mp
from sobits_sim_worlds.assets.model_inertia import inertial_xml

INDEX_REPO = 'ToxSam/open-source-3D-assets'
INDEX_REVISION = 'c0496c867dfa232ee5dc7ee631133d2753cf6285'
FILES_REPO = 'ToxSam/cc0-models-Polygonal-Mind'
FILES_REVISION = '56db2d4088512531a070d0bf3eb9d284d077528d'
RAW = 'https://raw.githubusercontent.com/%s/%s/%s'
BLOB = 'https://github.com/%s/blob/%s/%s'
CACHE = layout.EXPORT_DIR / 'toxsam'  # downloads; export/ is not in git and toxsam/ is never published

# ToxSam licence name -> (SPDX id, Hugging Face visibility). Anything not listed is private with its name kept.
LICENCES = {
    'CC0': ('CC0-1.0', 'public'),
    'CC0-1.0': ('CC0-1.0', 'public'),
    'CC-BY': ('CC-BY-4.0', 'public'),
    'CC-BY-4.0': ('CC-BY-4.0', 'public'),
}

# Typical largest extent (m) per ToxSam metadata "Type"; used to reject a wrong scale.
SIZES = {
    'Bin': (0.15, 0.7), 'Book': (0.1, 0.45), 'Bottle': (0.1, 0.45), 'Bowl': (0.08, 0.4), 'Box': (0.05, 1.0),
    'Chair': (0.4, 1.3), 'Container': (0.05, 0.6), 'Cup': (0.05, 0.2), 'Lamp': (0.15, 2.0),
    'Magazine': (0.15, 0.45), 'Mug': (0.06, 0.2), 'Paper': (0.02, 0.4), 'Pencil': (0.1, 0.25),
    'Plant': (0.1, 2.5), 'Plate': (0.1, 0.4), 'Pot': (0.08, 0.8), 'Sofa': (1.0, 3.5), 'Table': (0.4, 3.0),
    'Tablet': (0.12, 0.4),
}
ANY_SIZE = (0.01, 3.0)  # types without an entry
COACD_THRESHOLD = 0.05  # keeps the inside of the mugs, jars and bins open (checked on avatar-show)
# At most this many parts: CoACD then merges the floor of a bin or mug into one part. Uncapped (38 parts) it was
# four quadrants, and in MuJoCo a paper ball dropped 0.45 m onto their shared corner sank 2 cm into the floor.
MAX_HULLS = 16
# Vertices per part: PhysX's default hull limit, so all simulators get the same shapes. Without a limit the mug's base
# had 894 vertices and crept in MuJoCo at rest (3 deg, 2 mm in 20 s); at 64, 0.1 deg / 0.8 mm (the book 0.6 deg /
# 1.2 mm; SimReady's mustard bottle turns 3 deg in the same test). Fewer is worse: CoACD's decimation to 16 cut the
# book's cover to a third of its volume.
MAX_HULL_VERTICES = 64
Y_UP_TO_Z_UP = np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]])  # roll +pi/2


# ------------------------------------------------------------------------------------------------------- index

def _get(url, dest):
    dest = Path(dest)
    if not dest.exists():
        dest.parent.mkdir(parents=True, exist_ok=True)
        tmp = dest.with_suffix(dest.suffix + '.part')
        with urllib.request.urlopen(url, timeout=60) as r, open(tmp, 'wb') as f:
            shutil.copyfileobj(r, f)
        tmp.rename(dest)
    return dest


def index_file(path, revision=INDEX_REVISION, cache=CACHE):
    """A file of the index repository (data/...) at revision, downloaded once into the cache."""
    return _get(RAW % (INDEX_REPO, revision, path), Path(cache) / '_index' / revision / path)


def projects(revision=INDEX_REVISION, cache=CACHE):
    return {p['id']: p for p in json.loads(index_file('data/projects.json', revision, cache).read_text())}


def assets(project, revision=INDEX_REVISION, cache=CACHE):
    return json.loads(index_file('data/' + project['asset_data_file'], revision, cache).read_text())


def find(project_id, name, revision=INDEX_REVISION, cache=CACHE):
    """(project, asset) of an asset given by collection id (pm-avatar-show or avatar-show) and name or id."""
    allp = projects(revision, cache)
    project = allp.get(project_id) or allp.get('pm-' + project_id)
    if project is None:
        raise SystemExit('error: no ToxSam collection %s (one of: %s)' % (project_id, ', '.join(sorted(allp))))
    for a in assets(project, revision, cache):
        if name in (a['name'], a['id']):
            return project, a
    raise SystemExit('error: %s has no asset %s' % (project['id'], name))


def attributes(asset):
    return {t['trait_type']: t['value'] for t in (asset.get('metadata') or {}).get('attributes', [])}


def licence(project):
    """(SPDX id or the ToxSam name, visibility) of a collection."""
    name = (project.get('license') or 'unknown').strip()
    return LICENCES.get(name, (name if name else 'unknown', 'private'))


def file_path(asset):
    """Path of the GLB in the file repository (metadata.github_path, else from model_file_url)."""
    path = (asset.get('metadata') or {}).get('github_path')
    if not path:
        path = asset['model_file_url'].split('/main/', 1)[1]
    return path


def fetch_glb(asset, revision=FILES_REVISION, cache=CACHE):
    path = file_path(asset)
    dest = _get(RAW % (FILES_REPO, revision, path), Path(cache) / '_files' / revision / path)
    size = (asset.get('metadata') or {}).get('file_size')
    if size and dest.stat().st_size != size:
        raise SystemExit('error: %s is %d bytes, the index says %d (revision %s)'
                         % (path, dest.stat().st_size, size, revision))
    return dest


# -------------------------------------------------------------------------------------------------------- mesh

def load_glb(path):
    """(vertices Z-up, faces) of every mesh of a GLB in its scene frame (node transforms applied)."""
    import trimesh
    scene = trimesh.load(str(path), force='scene')
    mesh = scene.to_mesh() if hasattr(scene, 'to_mesh') else scene.dump(concatenate=True)
    return np.asarray(mesh.vertices, float) @ Y_UP_TO_Z_UP.T, np.asarray(mesh.faces, int)


def scale_for(vertices, height=None, length=None, scale=None):
    """Scale factor that gives the mesh (Z-up) this height, this largest extent, or the factor itself."""
    ext = vertices.max(0) - vertices.min(0)
    if scale:
        return float(scale)
    if height:
        return float(height) / ext[2]
    return float(length) / ext.max()


def size_problems(extent, kind):
    """Errors when the largest extent is outside the typical range of the ToxSam type."""
    lo, hi = SIZES.get(kind, ANY_SIZE)
    big = float(max(extent))
    if lo <= big <= hi:
        return []
    return ['largest extent %.3f m is outside %.2f-%.2f m, typical for a %s; pass --height, --length or --scale'
            % (big, lo, hi, kind if kind in SIZES else 'model of unknown type')]


def place(vertices, k):
    """(vertices scaled by k with the bottom centre at the origin, translation applied after scaling)."""
    v = vertices * k
    lo, hi = v.min(0), v.max(0)
    offset = -np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    return v + offset, offset


def convex_parts(vertices, faces, threshold=COACD_THRESHOLD, max_hulls=MAX_HULLS, max_vertices=MAX_HULL_VERTICES):
    """[(vertices, faces)] convex parts (CoACD, else one convex hull) and the method used."""
    import trimesh
    try:
        import coacd
    except ImportError:
        hull = trimesh.Trimesh(vertices, faces).convex_hull
        return [(np.asarray(hull.vertices), np.asarray(hull.faces))], 'convex hull (coacd not installed)'
    coacd.set_log_level('error')
    parts = coacd.run_coacd(coacd.Mesh(vertices, faces), threshold=threshold, max_convex_hull=max_hulls,
                            decimate=True, max_ch_vertex=max_vertices, seed=0)
    out = []
    for v, f in parts:
        hull = trimesh.Trimesh(v, f).convex_hull  # CoACD parts are convex; this also orients the faces outward
        out.append((np.asarray(hull.vertices), np.asarray(hull.faces)))
    return out, 'CoACD threshold %g (%d parts, at most %d vertices each)' % (threshold, len(out), max_vertices)


def write_obj(path, vertices, faces):
    lines = ['v %.6f %.6f %.6f' % tuple(v) for v in vertices]
    lines += ['f %d %d %d' % tuple(f + 1) for f in faces]
    Path(path).write_text('\n'.join(lines) + '\n')


# ------------------------------------------------------------------------------------------------------- model

def model_sdf(name, glb, k, offset, collisions, props=None, static=False):
    """model.sdf text: visual = the GLB (scale k, turned Z-up, moved by offset), one convex <collision> per part."""
    pose = '%.6g %.6g %.6g %.6g 0 0' % (offset[0], offset[1], offset[2], math.pi / 2)
    lines = ['<?xml version="1.0"?>', '<sdf version="1.11">', '  <model name="%s">' % name,
             '    <static>%s</static>' % ('true' if static else 'false'), '    <link name="link">']
    if props is not None:
        lines.append(inertial_xml(props, '      '))
    for i, obj in enumerate(collisions):
        lines += ['      <collision name="collision_%02d">' % i, '        <geometry>',
                  '          <mesh optimization="convex_hull">',
                  '            <uri>model://%s/meshes/collision/%s</uri>' % (name, obj), '          </mesh>',
                  '        </geometry>', '      </collision>']
    lines += ['      <visual name="visual">', '        <pose>%s</pose>' % pose, '        <geometry>',
              '          <mesh>', '            <uri>model://%s/meshes/%s</uri>' % (name, glb),
              '            <scale>%.6g %.6g %.6g</scale>' % (k, k, k), '          </mesh>', '        </geometry>',
              '      </visual>', '    </link>', '  </model>', '</sdf>']
    return '\n'.join(lines) + '\n'


def model_config(name, author, description):
    return ('<?xml version="1.0"?>\n<model>\n  <name>%s</name>\n  <version>1.0</version>\n'
            '  <sdf version="1.11">model.sdf</sdf>\n  <author>\n    <name>%s</name>\n  </author>\n'
            '  <description>%s</description>\n</model>\n' % (name, author, description))


def registry_entry(name, project, asset, spdx, visibility, changes, note):
    url = BLOB % (FILES_REPO, FILES_REVISION, file_path(asset))
    fields = [('source', 'toxsam'), ('author', project.get('creator_id') or 'unknown'), ('license', spdx),
              ('url', url), ('title', '%s (%s collection)' % (asset['name'], project['name'])),
              ('visibility', visibility), ('confirmed', 'false'), ('changes', changes), ('note', note)]
    quoted = ('changes', 'note', 'url', 'title')  # free text: JSON strings are valid YAML
    return '\n%s:\n' % name + ''.join('  %s: %s\n' % (k, json.dumps(v) if k in quoted else v) for k, v in fields)


def import_asset(project_id, asset_name, name, mass=None, static=False, height=None, length=None, scale=None,
                 threshold=COACD_THRESHOLD, max_hulls=MAX_HULLS, force=False, models_dir=layout.MODELS_DIR,
                 manifest=None, cache=CACHE, log=print):
    """Import one asset as models/<name>/ and add its registry entry; returns a report dict."""
    from sobits_sim_worlds.assets import registry
    manifest = Path(manifest or registry.MANIFEST)
    out = Path(models_dir) / name
    if out.exists() or name in registry.load(manifest):
        raise SystemExit('error: models/%s or its registry entry exists already' % name)
    if not (height or length or scale):
        raise SystemExit('error: give the real size: --height, --length or --scale')
    if not static and not (mass and mass > 0):
        raise SystemExit('error: a dynamic model needs --mass (kg), or pass --static')
    project, asset = find(project_id, asset_name, cache=cache)
    spdx, visibility = licence(project)
    kind = attributes(asset).get('Type', '')
    glb = fetch_glb(asset, cache=cache)
    vertices, faces = load_glb(glb)
    raw_extent = vertices.max(0) - vertices.min(0)
    k = scale_for(vertices, height, length, scale)
    v, offset = place(vertices, k)
    extent = v.max(0) - v.min(0)
    problems = size_problems(extent, kind)
    report = {'model': name, 'toxsam': '%s/%s' % (project['id'], asset['name']), 'type': kind, 'licence': spdx,
              'visibility': visibility, 'extent_glb': [round(float(x), 4) for x in raw_extent], 'scale': round(k, 6),
              'extent': [round(float(x), 4) for x in extent], 'problems': problems}
    if problems and not force:
        log('%s: %s' % (name, '; '.join(problems)))
        raise SystemExit(1)
    parts, method = convex_parts(v, faces, threshold, max_hulls)
    props = None
    if not static:
        props, _ = mp.from_parts([pv[pf] for pv, pf in parts], mass)
    (out / 'meshes' / 'collision').mkdir(parents=True)
    shutil.copyfile(glb, out / 'meshes' / (name + '.glb'))
    objs = []
    for i, (pv, pf) in enumerate(parts):
        objs.append('%s_%02d.obj' % (name, i))
        write_obj(out / 'meshes' / 'collision' / objs[-1], pv, pf)
    (out / 'model.sdf').write_text(model_sdf(name, name + '.glb', k, offset, objs, props, static))
    title = '%s (%s collection)' % (asset['name'], project['name'])
    (out / 'model.config').write_text(model_config(name, project.get('creator_id') or 'unknown',
                                                   'ToxSam %s, %s' % (asset['id'], title)))
    changes = ('glb unchanged (scaled %.4g, turned Z-up, origin at the bottom centre in model.sdf); collision: %s; '
               '%s' % (k, method, 'static' if static else 'mass %g kg, inertia from the collision' % mass))
    note = 'ToxSam %s; %s' % (asset['id'], ', '.join('%s %s' % kv for kv in attributes(asset).items()))
    if problems:
        note += '; size check overridden: ' + '; '.join(problems)
    with open(manifest, 'a') as f:
        f.write(registry_entry(name, project, asset, spdx, visibility, changes, note))
    report.update(collisions=len(parts), method=method, mass=mass, static=static,
                  inertia=props.as_dict() if props is not None else None)
    log(json.dumps(report))
    return report
