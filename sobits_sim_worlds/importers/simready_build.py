"""Build the simulator files of one SimReady package (ADR 0004). Needs pxr (usd-core), numpy and trimesh; coacd for
concave colliders, mujoco for the MuJoCo check, huggingface_hub for fetch(). Run through scripts/import_simready.py.

Frames: the entity frame of every simulator is the package's rigid body prim (/RootNode/Geometry/<obj>), so Isaac
(which moves that prim), MuJoCo and Gazebo agree on poses. The Isaac wrapper shifts the referenced root by the
inverse of the body transform; MuJoCo / Gazebo meshes are written in the body frame.
"""
import datetime
import json
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from sobits_sim_worlds.importers import simready

# Collider choice: a convex hull this much larger than the mesh is concave (cup, bowl, tray) -> CoACD.
CONCAVE_RATIO = 1.3
COACD_THRESHOLD = 0.05
MAX_HULLS = 32
CHANGES = ('Isaac: referenced unchanged (PhysX variant enabled, shifted to the rigid body frame); MuJoCo / Gazebo: '
           'mesh re-exported as OBJ in the rigid body frame, collision rebuilt (convex hull or CoACD), inertia '
           'computed from the mesh at the package mass')


# ---------------------------------------------------------------------------------------------------------- fetch

def fetch(asset, revision, root):
    """Download one package (all its files) at revision into root/_src/<revision>/<asset>; returns that dir."""
    from huggingface_hub import snapshot_download
    dest = simready.source_dir(asset, revision, root)
    if not (dest / 'com.nvidia.simready.packaging.json').exists():
        snapshot_download(simready.REPO_ID, repo_type='dataset', revision=revision,
                          allow_patterns=[asset + '/*'], local_dir=str(dest.parent))
    if not (dest / 'com.nvidia.simready.packaging.json').exists():
        raise SystemExit('error: %s has no package %s at %s' % (simready.REPO_ID, asset, revision))
    return dest


# ---------------------------------------------------------------------------------------------------- read package

def _json(path):
    return json.loads(Path(path).read_text())


def open_package(pkg):
    """(stage, root usd path, packaging json, SimReady_Metadata) with the PhysX variant selected."""
    entries = _json(pkg / '.metadata' / 'com.nvidia.simready.root_usds.json')['entries']
    root_usd = pkg / entries[0]
    stage = Usd.Stage.Open(str(root_usd))
    prim = stage.GetDefaultPrim()
    variants = prim.GetVariantSets()
    if 'PhysX' in variants.GetNames():
        variants.GetVariantSet('PhysX').SetVariantSelection('Enabled')
    meta = dict(stage.GetRootLayer().customLayerData.get('SimReady_Metadata', {}))
    return stage, root_usd, _json(pkg / 'com.nvidia.simready.packaging.json'), meta


def _prims(stage):
    return stage.Traverse(Usd.TraverseInstanceProxies())


def rigid_bodies(stage):
    return [p for p in _prims(stage) if p.HasAPI(UsdPhysics.RigidBodyAPI)]


def _world(prim):
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def body_in_root(stage, body):
    """Transform of the body prim relative to the default prim's parent frame minus the default prim's own ops."""
    root = stage.GetDefaultPrim()
    return _world(body) * _world(root).GetInverse()


def _texture(material):
    """(albedo png path or None, rgba) of a material's UsdPreviewSurface."""
    rgba = [0.8, 0.8, 0.8, 1.0]
    if not material:
        return None, rgba
    for prim in Usd.PrimRange(material.GetPrim()):
        shader = UsdShade.Shader(prim)
        if not shader or shader.GetIdAttr().Get() != 'UsdPreviewSurface':
            continue
        diffuse = shader.GetInput('diffuseColor')
        opacity = shader.GetInput('opacity')
        if opacity and opacity.Get() is not None and not opacity.HasConnectedSource():
            rgba[3] = float(opacity.Get())
        if diffuse is None:
            return None, rgba
        if diffuse.HasConnectedSource():
            src = diffuse.GetConnectedSource()[0]
            tex = UsdShade.Shader(src.GetPrim())
            file_input = tex.GetInput('file') if tex else None
            asset = file_input.Get() if file_input else None
            path = asset.resolvedPath if asset else ''
            return (path or None), rgba
        value = diffuse.Get()
        if value is not None:
            rgba[:3] = [float(v) for v in value]
        return None, rgba
    return None, rgba


def _friction(prim):
    """(static, dynamic, restitution) of the physics material bound to prim, else None."""
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial('physics')
    if not material or not material.GetPrim().HasAPI(UsdPhysics.MaterialAPI):
        return None
    api = UsdPhysics.MaterialAPI(material.GetPrim())
    return tuple(float(a.Get() or 0.0) for a in (api.GetStaticFrictionAttr(), api.GetDynamicFrictionAttr(),
                                                 api.GetRestitutionAttr()))


def mesh_parts(stage, body):
    """Triangulated parts of every mesh under the body, in the body frame: dicts with name, vertices (n, 3),
    faces (m, 3), uv (n, 2) or None, texture, rgba, collision (bool), mass (or None), friction."""
    to_body = _world(body).GetInverse()
    parts = []
    for prim in Usd.PrimRange(body, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(prim).ComputePurpose() == UsdGeom.Tokens.guide:
            continue
        mesh = UsdGeom.Mesh(prim)
        points = np.array(mesh.GetPointsAttr().Get() or [], dtype=float)
        counts = np.array(mesh.GetFaceVertexCountsAttr().Get() or [], dtype=int)
        indices = np.array(mesh.GetFaceVertexIndicesAttr().Get() or [], dtype=int)
        if not len(points) or not len(counts):
            continue
        m = _world(prim) * to_body
        rot = np.array([[m[i][j] for j in range(3)] for i in range(3)])
        points = points @ rot + np.array([m[3][0], m[3][1], m[3][2]])
        # Corner arrays (one entry per face vertex) so faceVarying uvs need no special case.
        starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
        tri_face, tri_corners = [], []
        for f, (s, n) in enumerate(zip(starts, counts)):
            for k in range(1, n - 1):
                tri_face.append(f)
                tri_corners.append((s, s + k, s + k + 1))
        tri_face, tri_corners = np.array(tri_face), np.array(tri_corners)
        uv_corner = None
        st = UsdGeom.PrimvarsAPI(prim).GetPrimvar('st')
        if st and st.HasValue():
            values = np.array(st.ComputeFlattened(), dtype=float)
            interp = st.GetInterpolation()
            if interp == UsdGeom.Tokens.faceVarying and len(values) == len(indices):
                uv_corner = values
            elif interp in (UsdGeom.Tokens.vertex, UsdGeom.Tokens.varying) and len(values) == len(points):
                uv_corner = values[indices]
        groups = []
        subsets = UsdGeom.Subset.GetGeomSubsets(mesh, UsdGeom.Tokens.face, 'materialBind')
        covered = np.zeros(len(counts), dtype=bool)
        for subset in subsets:
            faces = np.array(subset.GetIndicesAttr().Get() or [], dtype=int)
            covered[faces] = True
            groups.append((subset.GetPrim(), faces))
        rest = np.nonzero(~covered)[0]
        if len(rest):
            groups.append((prim, rest))
        mass = prim.GetAttribute('physics:mass')
        mass = float(mass.Get()) if mass and mass.HasAuthoredValue() and mass.Get() else None
        collision = prim.HasAPI(UsdPhysics.CollisionAPI)
        friction = _friction(prim)
        for gprim, faces in groups:
            sel = np.isin(tri_face, faces)
            corners = tri_corners[sel]
            if not len(corners):
                continue
            material, _ = UsdShade.MaterialBindingAPI(gprim).ComputeBoundMaterial()
            texture, rgba = _texture(material)
            vid = indices[corners.reshape(-1)]
            if uv_corner is not None:
                uv = uv_corner[corners.reshape(-1)]
                key = np.concatenate([vid[:, None].astype(float), np.round(uv, 6)], axis=1)
                uniq, inverse = np.unique(key, axis=0, return_inverse=True)
                verts, uvs = points[uniq[:, 0].astype(int)], uniq[:, 1:]
            else:
                uniq, inverse = np.unique(vid, return_inverse=True)
                verts, uvs = points[uniq], None
            parts.append({'name': '%s_%s' % (prim.GetName(), gprim.GetName()) if gprim != prim else prim.GetName(),
                          'vertices': verts, 'faces': inverse.reshape(-1, 3), 'uv': uvs,
                          'texture': texture if uvs is not None else None, 'rgba': rgba,
                          'collision': collision, 'mass': mass, 'friction': friction, 'mesh': str(prim.GetPath())})
    return parts


# --------------------------------------------------------------------------------------------------- write meshes

def write_obj(path, vertices, faces, uv=None, mtl=None):
    lines = []
    if mtl:
        lines += ['mtllib %s' % mtl[0], 'usemtl %s' % mtl[1]]
    # Vertex normals always: gz-physics dartsim drops (and with every collider dropped, crashes on) a mesh whose
    # normal count differs from its vertex count.
    normals = trimesh.Trimesh(vertices, faces, process=False).vertex_normals
    lines += ['v %.7g %.7g %.7g' % tuple(v) for v in vertices]
    lines += ['vn %.6g %.6g %.6g' % tuple(n) for n in normals]
    if uv is not None:
        lines += ['vt %.7g %.7g' % tuple(t) for t in uv]
        lines += ['f %d/%d/%d %d/%d/%d %d/%d/%d' % (a + 1, a + 1, a + 1, b + 1, b + 1, b + 1, c + 1, c + 1, c + 1)
                  for a, b, c in faces]
    else:
        lines += ['f %d//%d %d//%d %d//%d' % (a + 1, a + 1, b + 1, b + 1, c + 1, c + 1) for a, b, c in faces]
    Path(path).write_text('\n'.join(lines) + '\n')


def collision_mesh(parts):
    pieces = [trimesh.Trimesh(p['vertices'], p['faces'], process=False) for p in parts if p['collision']]
    if not pieces:
        pieces = [trimesh.Trimesh(p['vertices'], p['faces'], process=False) for p in parts]
    mesh = trimesh.util.concatenate(pieces)
    mesh.merge_vertices()
    return mesh


def solid_volume(mesh):
    """Volume of the solid a mesh encloses: exact when watertight, else from a filled voxel grid (SimReady meshes
    often have open seams); an open cavity (cup, tray) stays empty either way."""
    if mesh.is_watertight and mesh.volume > 1e-9:
        return mesh.volume
    return max(mesh.voxelized(max(mesh.extents) / 64).fill().volume, 1e-12)


def colliders(mesh, mode='auto'):
    """(kind, [trimesh hulls]): kind 'hull' or 'coacd'."""
    hull = mesh.convex_hull
    if mode == 'auto':
        mode = 'coacd' if hull.volume / solid_volume(mesh) > CONCAVE_RATIO else 'hull'
    if mode == 'hull':
        return 'hull', [hull]
    import coacd
    coacd.set_log_level('error')
    parts = coacd.run_coacd(coacd.Mesh(mesh.vertices, mesh.faces), threshold=COACD_THRESHOLD,
                            max_convex_hull=MAX_HULLS, seed=0)
    return 'coacd', [trimesh.Trimesh(v, f).convex_hull for v, f in parts]


def inertia(mesh, hulls, mass):
    """(com, 3x3 inertia) at mass: from the mesh when it is a closed solid, else from the colliders."""
    solid = mesh if mesh.is_watertight and mesh.volume > 1e-9 else trimesh.util.concatenate(hulls)
    if not solid.is_watertight or solid.volume <= 1e-9:
        solid = mesh.convex_hull
    scale = mass / solid.mass  # trimesh density 1: mass == volume
    return np.array(solid.center_mass), np.array(solid.moment_inertia) * scale


# ------------------------------------------------------------------------------------------------- simulator files

def _fmt(values):
    return ' '.join('%.7g' % v for v in values)


def write_meshes(out, asset, parts, hulls):
    """OBJ / MTL / textures under out/meshes; returns (visuals, collisions) as lists of dicts."""
    mdir = out / 'meshes'
    if mdir.exists():
        shutil.rmtree(mdir)
    mdir.mkdir(parents=True)
    visuals = []
    for i, p in enumerate(parts):
        name = 'visual_%02d' % i
        tex = None
        if p['texture'] and Path(p['texture']).exists():
            tex = Path(p['texture']).name
            if not (mdir / tex).exists():
                shutil.copy2(p['texture'], mdir / tex)
        mtl = None
        if tex or p['rgba']:
            mtl_lines = ['newmtl %s' % name, 'Kd %s' % _fmt(p['rgba'][:3]), 'd %.4g' % p['rgba'][3]]
            if tex:
                mtl_lines.append('map_Kd %s' % tex)
            (mdir / (name + '.mtl')).write_text('\n'.join(mtl_lines) + '\n')
            mtl = (name + '.mtl', name)
        write_obj(mdir / (name + '.obj'), p['vertices'], p['faces'], p['uv'], mtl)
        visuals.append({'name': name, 'file': name + '.obj', 'texture': tex, 'rgba': p['rgba']})
    collisions = []
    for i, h in enumerate(hulls):
        name = 'collision_%02d' % i
        write_obj(mdir / (name + '.obj'), h.vertices, h.faces)
        collisions.append({'name': name, 'file': name + '.obj'})
    return visuals, collisions


def write_mjcf(out, asset, visuals, collisions, mass, com, inertia_m, friction):
    mj = ET.Element('mujoco', model=asset)
    ET.SubElement(mj, 'compiler', meshdir='meshes', texturedir='meshes', angle='radian')
    default = ET.SubElement(mj, 'default')
    vis = ET.SubElement(default, 'default', {'class': 'visual'})
    ET.SubElement(vis, 'geom', type='mesh', contype='0', conaffinity='0', group='2', density='0')
    col = ET.SubElement(default, 'default', {'class': 'collision'})
    mu = friction[1] if friction else 0.5
    ET.SubElement(col, 'geom', type='mesh', group='3', density='0', rgba='0.5 0.5 0.5 0',
                  friction='%.4g 0.005 0.0001' % mu)
    assets = ET.SubElement(mj, 'asset')
    textures = {}
    for v in visuals:
        if v['texture']:
            if v['texture'] not in textures:
                textures[v['texture']] = 'texture_%02d' % len(textures)
                ET.SubElement(assets, 'texture', name=textures[v['texture']], type='2d', file=v['texture'])
            ET.SubElement(assets, 'material', name=v['name'], texture=textures[v['texture']],
                          rgba='1 1 1 %.4g' % v['rgba'][3])
        else:
            ET.SubElement(assets, 'material', name=v['name'], rgba=_fmt(v['rgba']))
        ET.SubElement(assets, 'mesh', name=v['name'], file=v['file'])
    for c in collisions:
        ET.SubElement(assets, 'mesh', name=c['name'], file=c['file'])
    world = ET.SubElement(mj, 'worldbody')
    body = ET.SubElement(world, 'body', name=asset)
    ET.SubElement(body, 'freejoint', name=asset + '_joint')
    i = inertia_m
    ET.SubElement(body, 'inertial', pos=_fmt(com), mass='%.7g' % mass,
                  fullinertia=_fmt([i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]]))
    for v in visuals:
        ET.SubElement(body, 'geom', {'class': 'visual', 'name': v['name'], 'mesh': v['name'], 'material': v['name']})
    for c in collisions:
        ET.SubElement(body, 'geom', {'class': 'collision', 'name': c['name'], 'mesh': c['name']})
    ET.indent(mj)
    path = out / (asset + '.xml')
    ET.ElementTree(mj).write(path, encoding='unicode')
    return path


def write_sdf(out, asset, visuals, collisions, mass, com, inertia_m, friction, meta):
    sdf = ET.Element('sdf', version='1.11')
    model = ET.SubElement(sdf, 'model', name=asset)
    link = ET.SubElement(model, 'link', name='link')
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'pose').text = _fmt(list(com) + [0, 0, 0])
    ET.SubElement(inertial, 'mass').text = '%.7g' % mass
    tensor = ET.SubElement(inertial, 'inertia')
    for tag, (a, b) in (('ixx', (0, 0)), ('ixy', (0, 1)), ('ixz', (0, 2)), ('iyy', (1, 1)), ('iyz', (1, 2)),
                        ('izz', (2, 2))):
        ET.SubElement(tensor, tag).text = '%.7g' % inertia_m[a, b]
    for v in visuals:
        visual = ET.SubElement(link, 'visual', name=v['name'])
        mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
        ET.SubElement(mesh, 'uri').text = 'meshes/' + v['file']
    mu = friction[1] if friction else 0.5
    for c in collisions:
        collision = ET.SubElement(link, 'collision', name=c['name'])
        mesh = ET.SubElement(ET.SubElement(collision, 'geometry'), 'mesh')
        ET.SubElement(mesh, 'uri').text = 'meshes/' + c['file']
        ode = ET.SubElement(ET.SubElement(ET.SubElement(collision, 'surface'), 'friction'), 'ode')
        ET.SubElement(ode, 'mu').text = '%.4g' % mu
        ET.SubElement(ode, 'mu2').text = '%.4g' % mu
    ET.indent(sdf)
    path = out / 'model.sdf'
    ET.ElementTree(sdf).write(path, encoding='unicode', xml_declaration=True)
    write_model_config(out, asset, meta, CHANGES)
    return path


def write_model_config(out, asset, meta, changes):
    config = ET.Element('model')
    ET.SubElement(config, 'name').text = asset
    ET.SubElement(config, 'version').text = '1.0'
    ET.SubElement(config, 'sdf', version='1.11').text = 'model.sdf'
    author = ET.SubElement(config, 'author')
    ET.SubElement(author, 'name').text = str(meta.get('author', 'NVIDIA'))
    ET.SubElement(config, 'description').text = ('NVIDIA SimReady asset %s (CC-BY-4.0), %s' % (asset, changes))
    ET.indent(config)
    ET.ElementTree(config).write(out / 'model.config', encoding='unicode', xml_declaration=True)


def write_isaac(out, asset, root_usd, body_rel, body_path, revision):
    """Wrapper stage: /<asset>/asset references the package root with the PhysX variant enabled, shifted by the
    inverse body transform so the rigid body frame sits at the model origin."""
    layer = Sdf.Layer.CreateAnonymous('.usda')
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    top = UsdGeom.Xform.Define(stage, '/' + asset)
    stage.SetDefaultPrim(top.GetPrim())
    inner = UsdGeom.Xform.Define(stage, '/%s/asset' % asset)
    inner.GetPrim().GetReferences().AddReference(os.path.relpath(root_usd, out))
    inner.GetPrim().GetVariantSet('PhysX').SetVariantSelection('Enabled')
    inner.ClearXformOpOrder()
    inner.AddTransformOp().Set(body_rel.GetInverse())
    rel_body = 'asset/' + '/'.join(str(body_path).split('/')[2:])  # /RootNode/Geometry/<obj> -> Geometry/<obj>
    layer.customLayerData = {'sobits_rigid_body': rel_body, 'simready_revision': revision,
                             'simready_source': '%s/%s' % (simready.REPO_ID, asset)}
    path = out / (asset + '.usda')
    layer.Export(str(path))
    return path, rel_body


# ------------------------------------------------------------------------------------- usd2sdf / sdf2mjcf route

CONVERTED = 'gz'  # usd2sdf output (meshes, textures) under the asset dir
CHANGES_CONVERTED = ('Isaac: referenced unchanged (PhysX variant enabled, shifted to the rigid body frame); Gazebo: '
                     'converted with gz-usd usd2sdf (mass, inertia, friction and convex-decomposition colliders from '
                     'the package), model frame moved to the rigid body; MuJoCo: converted from that SDF with '
                     'gz-mujoco sdf2mjcf (CoACD colliders)')
_MAP_TAGS = ('uri', 'albedo_map', 'normal_map', 'roughness_map', 'metalness_map', 'emissive_map', 'light_map')


def _tool(var, name):
    """A converter binary: $<var>, else <name> on PATH."""
    path = os.environ.get(var) or shutil.which(name)
    if not path:
        raise RuntimeError('%s not found (set %s)' % (name, var))
    return path


def _run(cmd, cwd, env=None):
    proc = subprocess.run([str(c) for c in cmd], cwd=str(cwd), env=env, capture_output=True, text=True)
    if proc.returncode != 0:
        tail = (proc.stderr or proc.stdout).strip()[-300:]
        raise RuntimeError('%s exited %d: %s' % (Path(cmd[0]).name, proc.returncode, tail))
    return proc


def convert_sdf(out, asset, stage, meta):
    """Gazebo model.sdf from the package with usd2sdf ($USD2SDF_BIN; $USD_PATH/lib is put on LD_LIBRARY_PATH).

    The stage (PhysX variant enabled) is flattened and converted under out/gz; the model is renamed to the asset,
    its single link moved to the model frame (the model frame becomes the rigid body frame, ADR 0004) and its
    file references made relative to out. Returns (path, link pose in the root the link had)."""
    work = out / CONVERTED
    shutil.rmtree(work, ignore_errors=True)
    work.mkdir(parents=True)
    flat = work / (asset + '.usda')
    stage.Flatten().Export(str(flat))
    env = dict(os.environ)
    if env.get('USD_PATH'):
        libs = [os.path.join(env['USD_PATH'], 'lib'), env.get('LD_LIBRARY_PATH', '')]
        env['LD_LIBRARY_PATH'] = os.pathsep.join(filter(None, libs))
    proc = _run([_tool('USD2SDF_BIN', 'usd2sdf'), flat.name, 'world.sdf'], work, env)
    flat.unlink()
    if not (work / 'world.sdf').exists() or 'Errors occurred' in proc.stderr:
        raise RuntimeError('usd2sdf: %s' % proc.stderr.strip()[-300:])
    models = ET.parse(work / 'world.sdf').getroot().findall('world/model')
    if len(models) != 1:
        raise RuntimeError('usd2sdf made %d models (one expected)' % len(models))
    model = models[0]
    links = model.findall('link')
    if len(links) != 1 or model.findtext('static', 'false').strip() == 'true':
        raise RuntimeError('usd2sdf made %d links, static %s (one dynamic link expected)'
                           % (len(links), model.findtext('static')))
    model.set('name', asset)
    pose = links[0].find('pose')
    link_pose = [float(v) for v in (pose.text.split() if pose is not None and pose.text else [0] * 6)]
    if pose is not None:
        links[0].remove(pose)
    for tag in _MAP_TAGS:
        for e in model.iter(tag):
            if e.text and not os.path.isabs(e.text) and '://' not in e.text:
                e.text = '%s/%s' % (CONVERTED, e.text.strip())
    sdf = ET.Element('sdf', version='1.11')
    sdf.append(model)
    ET.indent(sdf)
    path = out / 'model.sdf'
    ET.ElementTree(sdf).write(path, encoding='unicode', xml_declaration=True)
    write_model_config(out, asset, meta, CHANGES_CONVERTED)
    return path, link_pose


def convert_mjcf(out, asset, sdf_path, threshold=COACD_THRESHOLD):
    """<asset>.xml (and assets/) from model.sdf with sdf2mjcf ($SDF2MJCF_BIN), concave colliders split by CoACD."""
    xml = out / (asset + '.xml')
    shutil.rmtree(out / 'assets', ignore_errors=True)
    _run([_tool('SDF2MJCF_BIN', 'sdf2mjcf'), '--use-quat', '--convex-decomposition', '--coacd-threshold',
          str(threshold), sdf_path.name, xml.name], out)
    return xml


def sdf_summary(path):
    """(mass, [collision mesh optimizations], ode mu or None) of a model.sdf."""
    link = ET.parse(path).getroot().find('model/link')
    mass = float(link.findtext('inertial/mass', '0'))
    opts = [m.get('optimization', 'none') for m in link.iterfind('collision/geometry/mesh')]
    mu = link.findtext('collision/surface/friction/ode/mu')
    return mass, opts, (float(mu) if mu else None)


# ------------------------------------------------------------------------------------------------------- checks

def check_mjcf(path, seconds=2.0):
    """'ok' when the model compiles and a drop onto a floor settles; else 'failed: <reason>'."""
    try:
        import mujoco
    except ImportError:
        return 'failed: mujoco not installed in the importer python'
    scene = ('<mujoco><include file="%s"/><worldbody><geom name="_check_floor" type="plane" size="2 2 0.1"/>'
             '</worldbody></mujoco>' % path.name)
    tmp = path.parent / '_drop_check.xml'
    try:
        tmp.write_text(scene)
        model = mujoco.MjModel.from_xml_path(str(tmp))
        data = mujoco.MjData(model)
        data.qpos[2] = 0.3
        steps = int(seconds / model.opt.timestep)
        for _ in range(steps):
            mujoco.mj_step(model, data)
        if not np.all(np.isfinite(data.qpos)):
            return 'failed: simulation diverged'
        if abs(data.qvel[:3]).max() > 0.05:
            return 'failed: still moving after %.1f s (%.3f m/s)' % (seconds, abs(data.qvel[:3]).max())
        if data.qpos[2] < -0.01:
            return 'failed: fell through the floor'
        return 'ok'
    except Exception as exc:  # compile errors are ValueError; keep any other reason too
        return 'failed: %s' % str(exc).splitlines()[0][:200]
    finally:
        tmp.unlink(missing_ok=True)


def check_sdf(path):
    gz = shutil.which('gz')
    if not gz:
        return 'ok (unchecked: no gz)'
    proc = subprocess.run([gz, 'sdf', '-k', str(path)], capture_output=True, text=True)
    out = (proc.stdout + proc.stderr).strip()
    return 'ok' if proc.returncode == 0 and 'Valid' in out else 'failed: gz sdf -k: %s' % out[-300:]


# ------------------------------------------------------------------------------------------------------- import

def build(asset, revision=simready.REVISION, root=None, formats=simready.SIMS, collision='auto', log=print,
          converter='builtin'):
    """Fetch and convert one asset; converter 'usd2sdf' (gz-usd + gz-mujoco) or 'builtin' (this module's writers)."""
    root = Path(root or simready.cache_root())
    pkg = fetch(asset, revision, root)
    stage, root_usd, packaging, meta = open_package(pkg)
    out = simready.asset_dir(asset, root)
    out.mkdir(parents=True, exist_ok=True)
    old = simready.info(asset, root) or {}
    status = dict(old.get('status', {})) if old.get('revision') == revision else {}
    bodies = rigid_bodies(stage)
    data = {
        'asset': asset, 'revision': revision, 'repo': simready.REPO_ID,
        'url': 'https://huggingface.co/datasets/%s/tree/%s/%s' % (simready.REPO_ID, revision, asset),
        'package_id': packaging.get('package_id'), 'license': packaging.get('license') or meta.get('asset_license'),
        'author': meta.get('author', 'NVIDIA'), 'category': meta.get('category'),
        'extents': [float(v) for v in meta.get('asset_extents', [])],
        'root_usd': os.path.relpath(root_usd, root), 'changes': CHANGES,
        'generated': datetime.date.today().isoformat(),
    }
    if len(bodies) != 1:
        reason = 'failed: %d rigid bodies (one expected)' % len(bodies)
        data.update(rigid_body=None, status={s: reason for s in simready.SIMS})
        (out / simready.INFO).write_text(json.dumps(data, indent=2) + '\n')
        log('%s: %s' % (asset, reason))
        return data
    body = bodies[0]
    body_rel = body_in_root(stage, body)
    if 'isaac' in formats:
        _, rel_body = write_isaac(out, asset, root_usd, body_rel, body.GetPath(), revision)
        data['rigid_body'] = rel_body
        status['isaac'] = 'ok'
    else:
        data['rigid_body'] = 'asset/' + '/'.join(str(body.GetPath()).split('/')[2:])
    data['body_offset'] = [round(float(v), 6) for v in body_rel.ExtractTranslation()]
    if {'mujoco', 'gz'} & set(formats) and converter == 'usd2sdf':
        data['changes'] = CHANGES_CONVERTED
        shutil.rmtree(out / 'meshes', ignore_errors=True)  # builtin writer output
        try:
            sdf_path, link_pose = convert_sdf(out, asset, stage, meta)
            mass, opts, mu = sdf_summary(sdf_path)
            data.update(mass=round(mass, 6), collision='usd2sdf: %s' % ', '.join(opts), friction=mu,
                        converter='usd2sdf + sdf2mjcf', usd2sdf_link_pose=link_pose)
            if 'gz' in formats:
                status['gz'] = check_sdf(sdf_path)
            if 'mujoco' in formats:
                status['mujoco'] = check_mjcf(convert_mjcf(out, asset, sdf_path))
        except Exception as exc:
            reason = 'failed: %s' % str(exc).splitlines()[0][:200]
            for sim in ('mujoco', 'gz'):
                if sim in formats:
                    status[sim] = reason
    elif {'mujoco', 'gz'} & set(formats):
        shutil.rmtree(out / CONVERTED, ignore_errors=True)
        shutil.rmtree(out / 'assets', ignore_errors=True)
        try:
            parts = mesh_parts(stage, body)
            if not parts:
                raise ValueError('no mesh under %s' % body.GetPath())
            cmesh = collision_mesh(parts)
            masses = {p['mesh']: p['mass'] for p in parts if p['mass']}
            mass = sum(masses.values()) or float(meta.get('mass') or 0) or float(cmesh.convex_hull.volume * 500)
            kind, hulls = colliders(cmesh, collision)
            com, inertia_m = inertia(cmesh, hulls, mass)
            friction = next((p['friction'] for p in parts if p['friction']), None)
            visuals, collisions = write_meshes(out, asset, parts, hulls)
            data.update(mass=round(mass, 6), collision='%s (%d)' % (kind, len(hulls)),
                        friction=list(friction) if friction else None)
            if 'mujoco' in formats:
                status['mujoco'] = check_mjcf(write_mjcf(out, asset, visuals, collisions, mass, com, inertia_m,
                                                         friction))
            if 'gz' in formats:
                status['gz'] = check_sdf(write_sdf(out, asset, visuals, collisions, mass, com, inertia_m, friction,
                                                   meta))
        except Exception as exc:
            reason = 'failed: %s' % str(exc).splitlines()[0][:200]
            for sim in ('mujoco', 'gz'):
                if sim in formats:
                    status[sim] = reason
    data['status'] = status
    (out / simready.INFO).write_text(json.dumps(data, indent=2) + '\n')
    log('%s: %s' % (asset, ', '.join('%s %s' % kv for kv in sorted(status.items()))))
    return data
