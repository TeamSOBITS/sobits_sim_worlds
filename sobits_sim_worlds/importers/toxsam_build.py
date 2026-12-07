"""Build the simulator files of one ToxSam model from its recipe in config/toxsam_assets.yaml (ADR 0005).

ToxSam's repository is an index, not a file host: data/projects.json lists the collections with their licence,
data/assets/<project>.json lists each collection's assets, and the GLB files live in another repository
(ToxSam/cc0-models-Polygonal-Mind for every collection today). Both repositories are read at pinned commits.

One build (importers.toxsam.ensure() runs it through scripts/import_toxsam.py on first use):
  1. scale: the meshes are game props with no fixed scale (avatar-show's jar is 0.41 m tall, its desk bin 0.77 m),
     so the recipe gives the real size: height, length (largest extent) or scale. The GLB is turned Z-up (glTF is
     Y-up) and scaled; the result must lie in the typical size range of the asset's ToxSam type, else the build
     stops (force: true overrides), which catches a wrong axis or unit.
  2. frame: the model origin is the bottom centre of the scaled mesh, so a pose z is the surface it stands on.
  3. collision: CoACD splits the mesh into convex parts (meshes/collision/*.obj, with vertex normals, which dartsim
     needs); each is one plain mesh <collision>, which Gazebo, sdf2usd (convex decomposition of a dynamic mesh) and
     sdf2mjcf take as they are.
     No optimization="convex_hull": the parts are hulls already. With it (and OBJs without normals) a first spawn
     kept Gazebo's sim thread busy for 4-9 s, ros_gz_sim's spawn_entity timed out and lost the entity (ADR 0005).
  4. inertia: centre of mass and inertia of those parts at the recipe mass, uniform density (a static model has
     no inertial).
  5. files: model.sdf (relative uris; the visual is the unmodified GLB with a <scale> and a pose), <name>.usda
     (gz-usd sdf2usd, $SDF2USD_BIN, $USD_PATH) and <name>.xml (gz-mujoco sdf2mjcf, $SDF2MJCF_BIN), each checked
     (gz sdf -k, a USD that opens, a MuJoCo drop onto a floor); toxsam.json records the recipe and the status.
Needs numpy, scipy, trimesh, PyYAML and coacd (convex hull of the whole mesh without it); mujoco for its check.
"""
import datetime
import json
import math
import os
import shutil
import subprocess
import urllib.request
from pathlib import Path

import numpy as np

from sobits_sim_worlds.assets import mass_properties as mp
from sobits_sim_worlds.assets.model_inertia import inertial_xml
from sobits_sim_worlds.export import MJCF_MAX_HULL_VERTICES
from sobits_sim_worlds.importers import toxsam

INDEX_REPO = 'ToxSam/open-source-3D-assets'
INDEX_REVISION = 'c0496c867dfa232ee5dc7ee631133d2753cf6285'
FILES_REPO = 'ToxSam/cc0-models-Polygonal-Mind'
FILES_REVISION = '56db2d4088512531a070d0bf3eb9d284d077528d'
RAW = 'https://raw.githubusercontent.com/%s/%s/%s'
BLOB = 'https://github.com/%s/blob/%s/%s'

# ToxSam licence name -> SPDX id. Any other name is kept as it is (the model is built for local use only, never
# re-hosted, but check_model_assets.py flags a licence it does not know).
LICENCES = {'CC0': 'CC0-1.0', 'CC0-1.0': 'CC0-1.0', 'CC-BY': 'CC-BY-4.0', 'CC-BY-4.0': 'CC-BY-4.0'}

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


def index_file(path, revision=INDEX_REVISION, cache=None):
    """A file of the index repository (data/...) at revision, downloaded once into the cache."""
    return _get(RAW % (INDEX_REPO, revision, path), Path(cache or toxsam.cache_root()) / '_index' / revision / path)


def projects(revision=INDEX_REVISION, cache=None):
    return {p['id']: p for p in json.loads(index_file('data/projects.json', revision, cache).read_text())}


def assets(project, revision=INDEX_REVISION, cache=None):
    return json.loads(index_file('data/' + project['asset_data_file'], revision, cache).read_text())


def find(project_id, name, revision=INDEX_REVISION, cache=None):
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
    """SPDX id (else the ToxSam name, or 'unknown') of a collection's licence."""
    name = (project.get('license') or '').strip()
    return LICENCES.get(name, name or 'unknown')


def file_path(asset):
    """Path of the GLB in the file repository (metadata.github_path, else from model_file_url)."""
    path = (asset.get('metadata') or {}).get('github_path')
    if not path:
        path = asset['model_file_url'].split('/main/', 1)[1]
    return path


def fetch_glb(asset, revision=FILES_REVISION, cache=None):
    path = file_path(asset)
    dest = _get(RAW % (FILES_REPO, revision, path), Path(cache or toxsam.cache_root()) / '_files' / revision / path)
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
    return ['largest extent %.3f m is outside %.2f-%.2f m, typical for a %s; give height, length or scale'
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


def vertex_normals(vertices, faces):
    """Unit normal per vertex: the area-weighted sum of its faces' normals."""
    v, f = np.asarray(vertices, float), np.asarray(faces, int)
    face_n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    n = np.zeros_like(v)
    for k in range(3):
        np.add.at(n, f[:, k], face_n)
    length = np.linalg.norm(n, axis=1, keepdims=True)
    return n / np.where(length > 0, length, 1.0)


def write_obj(path, vertices, faces):
    """OBJ with vertex normals: dartsim ignores a mesh without them (and gzserver crashed when every collision of a
    model was ignored, ADR 0004)."""
    lines = ['v %.6f %.6f %.6f' % tuple(v) for v in vertices]
    lines += ['vn %.6f %.6f %.6f' % tuple(n) for n in vertex_normals(vertices, faces)]
    lines += ['f %d//%d %d//%d %d//%d' % tuple(i + 1 for i in f for _ in (0, 1)) for f in faces]
    Path(path).write_text('\n'.join(lines) + '\n')


# ------------------------------------------------------------------------------------------------------- model

def model_sdf(name, glb, k, offset, collisions, props=None, static=False):
    """model.sdf text: visual = the GLB (scale k, turned Z-up, moved by offset), one <collision> per convex part;
    uris relative to model.sdf, so the cached model loads from any directory."""
    pose = '%.6g %.6g %.6g %.6g 0 0' % (offset[0], offset[1], offset[2], math.pi / 2)
    lines = ['<?xml version="1.0"?>', '<sdf version="1.11">', '  <model name="%s">' % name,
             '    <static>%s</static>' % ('true' if static else 'false'), '    <link name="link">']
    if props is not None:
        lines.append(inertial_xml(props, '      '))
    for i, obj in enumerate(collisions):
        lines += ['      <collision name="collision_%02d">' % i, '        <geometry>',
                  '          <mesh>',
                  '            <uri>meshes/collision/%s</uri>' % obj, '          </mesh>',
                  '        </geometry>', '      </collision>']
    lines += ['      <visual name="visual">', '        <pose>%s</pose>' % pose, '        <geometry>',
              '          <mesh>', '            <uri>meshes/%s</uri>' % glb,
              '            <scale>%.6g %.6g %.6g</scale>' % (k, k, k), '          </mesh>', '        </geometry>',
              '      </visual>', '    </link>', '  </model>', '</sdf>']
    return '\n'.join(lines) + '\n'


def model_config(name, author, description):
    return ('<?xml version="1.0"?>\n<model>\n  <name>%s</name>\n  <version>1.0</version>\n'
            '  <sdf version="1.11">model.sdf</sdf>\n  <author>\n    <name>%s</name>\n  </author>\n'
            '  <description>%s</description>\n</model>\n' % (name, author, description))


# ------------------------------------------------------------------------------------------------------ recipes

def new_entry(collection, asset_name, name, height=None, length=None, scale=None, mass=None, static=False,
              force=False, cache=None):
    """(config/toxsam_assets.yaml entry text, report) for a new model; checks the size without building."""
    toxsam.parse_uri(toxsam.SCHEME + name)
    if not (height or length or scale):
        raise SystemExit('error: give the real size: --height, --length or --scale')
    if not static and not (mass and mass > 0):
        raise SystemExit('error: a dynamic model needs --mass (kg), or pass --static')
    project, asset = find(collection, asset_name, cache=cache)
    vertices, _ = load_glb(fetch_glb(asset, cache=cache))
    k = scale_for(vertices, height, length, scale)
    extent = (vertices * k).max(0) - (vertices * k).min(0)
    kind = attributes(asset).get('Type', '')
    problems = size_problems(extent, kind)
    if problems and not force:
        raise SystemExit('error: %s: %s' % (name, '; '.join(problems)))
    fields = [('collection', project['id']), ('asset', asset['name']), ('revision', FILES_REVISION)]
    fields += [(key, v) for key, v in (('height', height), ('length', length), ('scale', scale)) if v]
    fields += [('static', 'true')] if static else [('mass', mass)]
    fields += [('force', 'true')] if force else []
    fields += [('title', '%s (%s collection)' % (asset['name'], project['name'])),
               ('author', project.get('creator_id') or 'unknown'), ('license', licence(project)),
               ('url', BLOB % (FILES_REPO, FILES_REVISION, file_path(asset))), ('confirmed', 'false'),
               ('note', 'ToxSam %s; %s' % (asset['id'], ', '.join('%s %s' % kv for kv in attributes(asset).items())))]
    quoted = ('note', 'url', 'title')  # free text: JSON strings are valid YAML
    text = '\n%s:\n' % name + ''.join('  %s: %s\n' % (key, json.dumps(v) if key in quoted else v) for key, v in fields)
    report = {'model': name, 'toxsam': '%s/%s' % (project['id'], asset['name']), 'type': kind,
              'scale': round(k, 6), 'extent': [round(float(x), 4) for x in extent], 'problems': problems}
    return text, report


def recipe_problems(e):
    """Errors of a recipe that stop a build."""
    errors = []
    sizes = [key for key in ('height', 'length', 'scale') if e.get(key)]
    if len(sizes) != 1:
        errors.append('give exactly one of height, length, scale (the GLBs have game scale)')
    if not e.get('static') and not (isinstance(e.get('mass'), (int, float)) and e['mass'] > 0):
        errors.append('a dynamic model needs mass (kg), or static: true')
    for key in ('collection', 'asset', 'revision'):
        if not e.get(key):
            errors.append('missing ' + key)
    return errors


# ------------------------------------------------------------------------------------------- converters, checks

def _env_with_usd():
    env = dict(os.environ)
    if env.get('USD_PATH'):
        lib = os.path.join(env['USD_PATH'], 'lib')
        env['LD_LIBRARY_PATH'] = os.pathsep.join(filter(None, [lib, env.get('LD_LIBRARY_PATH', '')]))
    return env


def _run(cmd, cwd, env=None):
    proc = subprocess.run([str(c) for c in cmd], cwd=str(cwd), env=env, capture_output=True, text=True)
    if proc.returncode != 0:
        tail = (proc.stderr or proc.stdout).strip()[-300:]
        raise RuntimeError('%s exited %d: %s' % (Path(cmd[0]).name, proc.returncode, tail))
    return proc


def _tool(var, name):
    path = os.environ.get(var) or shutil.which(name)
    if not path:
        raise RuntimeError('%s not found (set %s)' % (name, var))
    return path


def convert_usd(out, name):
    """<name>.usda (textures under materials/) from model.sdf with gz-usd sdf2usd ($SDF2USD_BIN; $USD_PATH/lib for
    its OpenUSD). Absolute paths: given a bare file name, sdf2usd makes a directory of that name for materials/."""
    usd = (out / (name + '.usda')).resolve()
    _run([_tool('SDF2USD_BIN', 'sdf2usd'), (out / 'model.sdf').resolve(), usd], out, _env_with_usd())
    return usd


def convert_mjcf(out, name):
    """<name>.xml (and assets/) from model.sdf with gz-mujoco sdf2mjcf ($SDF2MJCF_BIN). The collision parts are
    convex already, so its convex decomposition keeps one hull per part."""
    xml = out / (name + '.xml')
    shutil.rmtree(out / 'assets', ignore_errors=True)
    _run([_tool('SDF2MJCF_BIN', 'sdf2mjcf'), '--use-quat', '--convex-decomposition', '--max-hull-vertices',
          str(MJCF_MAX_HULL_VERTICES), 'model.sdf', xml.name], out)
    return xml


def check_usd(path, static=False):
    """'ok' when the USD opens and has one rigid body (none for a static model); unchecked without pxr."""
    try:
        from pxr import Usd, UsdPhysics
    except ImportError:
        return 'ok (unchecked: no pxr)'
    stage = Usd.Stage.Open(str(path))
    if stage is None:
        return 'failed: the USD does not open'
    bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    want = 0 if static else 1
    return 'ok' if len(bodies) == want else 'failed: %d rigid bodies (%d expected)' % (len(bodies), want)


def build(name, root=None, manifest=None, log=print):
    """Build one model from its recipe into <cache>/<name>/; records toxsam.json and returns its data."""
    from sobits_sim_worlds.importers import sim_checks
    manifest = manifest or toxsam.MANIFEST
    e = toxsam.entry(name, manifest)
    problems = recipe_problems(e)
    if problems:
        raise SystemExit('error: %s in %s: %s' % (name, Path(manifest).name, '; '.join(problems)))
    root = Path(root or toxsam.cache_root())
    project, asset = find(e['collection'], e['asset'], cache=root)
    glb = fetch_glb(asset, e['revision'], root)
    vertices, faces = load_glb(glb)
    k = scale_for(vertices, e.get('height'), e.get('length'), e.get('scale'))
    v, offset = place(vertices, k)
    extent = v.max(0) - v.min(0)
    kind = attributes(asset).get('Type', '')
    problems = size_problems(extent, kind)
    if problems and not e.get('force'):
        raise SystemExit('error: %s: %s (force: true overrides)' % (name, '; '.join(problems)))
    static = bool(e.get('static'))
    parts, method = convex_parts(v, faces, e.get('coacd_threshold', COACD_THRESHOLD), e.get('max_hulls', MAX_HULLS))
    props = None if static else mp.from_parts([pv[pf] for pv, pf in parts], e['mass'])[0]
    out = toxsam.model_dir(name, root)
    shutil.rmtree(out, ignore_errors=True)
    (out / 'meshes' / 'collision').mkdir(parents=True)
    shutil.copyfile(glb, out / 'meshes' / (name + '.glb'))
    objs = []
    for i, (pv, pf) in enumerate(parts):
        objs.append('%s_%02d.obj' % (name, i))
        write_obj(out / 'meshes' / 'collision' / objs[-1], pv, pf)
    sdf = out / 'model.sdf'
    sdf.write_text(model_sdf(name, name + '.glb', k, offset, objs, props, static))
    (out / 'model.config').write_text(model_config(name, project.get('creator_id') or 'unknown',
                                                   'ToxSam %s, %s' % (asset['id'], e.get('title', asset['name']))))
    status = {'gz': sim_checks.check_sdf(sdf)}
    for sim, convert, check in (('isaac', convert_usd, lambda p: check_usd(p, static)),
                                ('mujoco', convert_mjcf, sim_checks.check_mjcf)):
        try:
            status[sim] = check(convert(out, name))
        except Exception as exc:
            status[sim] = 'failed: %s' % str(exc).splitlines()[0][:200]
    data = {
        'name': name, 'recipe': toxsam.recipe(e), 'toxsam': '%s/%s (%s)' % (project['id'], asset['name'], asset['id']),
        'url': BLOB % (FILES_REPO, e['revision'], file_path(asset)), 'license': licence(project),
        'author': project.get('creator_id'), 'type': kind, 'scale': round(k, 6),
        'extent': [round(float(x), 4) for x in extent], 'size_problems': problems, 'collision': method,
        'collisions': len(parts), 'static': static, 'mass': None if static else e['mass'],
        'inertia': props.as_dict() if props is not None else None,
        'changes': 'glb unchanged (scaled %.4g, turned Z-up, origin at the bottom centre); collision: %s; %s'
                   % (k, method, 'static' if static else 'mass %g kg, inertia from the collision' % e['mass']),
        'generated': datetime.date.today().isoformat(), 'status': status,
    }
    (out / toxsam.INFO).write_text(json.dumps(data, indent=2) + '\n')
    log('%s: %s' % (name, ', '.join('%s %s' % kv for kv in sorted(status.items()))))
    return data
