"""Build real2sim:// models (importers/real2sim.py) into <cache>/<name>/: numpy, scipy, trimesh, fast_simplification,
Pillow and mujoco (the load check); run by scripts/import_real2sim.py in the importer venv.

object (cup, plate), all read from real2sim's <name>.xml: its textured visual decimated to VIS_FACES (UVs carried
over from the nearest source face), its convex collision parts (mesh scale applied), their contact, and the mass and
inertia MuJoCo compiles from it.
  meshes/<name>_vis.obj, .mtl, <name>.png    Gazebo / MuJoCo visual
  meshes/collision/<name>_NNN.obj            collision parts (MuJoCo, Gazebo; Isaac inlines them, at most 60 vertices)
  model.sdf, <name>.xml, <name>.usda         one link / body "body" (MuJoCo: the body takes the model name)
room: the visual-only background baked from real2sim's 3DGS room (floor, workspace patch, walls; static, no collision)
and the lights its look was tuned under, per simulator: MuJoCo real2sim's run_01 lights (surfaces drawn so their
colour equals the texture under them), Isaac Sim emissive surfaces plus the sun and sky dome of the empty shell,
Gazebo the textured surfaces under the empty shell's sun.
"""
import datetime
import json
import os
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from sobits_sim_worlds.export.mjcf_postprocess import priority_of
from sobits_sim_worlds.importers import real2sim, sim_checks

ASSETS_ENV = 'SOBITS_REAL2SIM_ASSETS'
ASSETS_DEFAULT = '~/airoa0/real2sim/repo/robosuite_env/assets'
LICENSE = 'Apache-2.0 (AIRoA yubi-real2sim, robosuite_env/assets/trellis_cup_plate)'
USD_MAX_HULL_VERTS = 60  # PhysX re-cooks larger hulls with its own approximation
VIS_FACES, USD_VIS_FACES = 100000, 30000  # Gazebo / MuJoCo textured visual; Isaac vertex colours (source: ~2 M)
TORSIONAL_PATCH_RADIUS = 0.05  # PhysX: torsional friction of condim 4 (0.05 = mu * radius)
# room (under the asset root): Isaac's renderer sharpens, so it takes the unsharpened bake only in the others
ROOM = dict(floor_png='rug_floor_unsharp0.png', usd_floor_png='rug_floor.png', patch_png='floor_patch.png',
            floor_z=0.0005, patch_z=0.0008)
# real2sim run_01's lights in the SOBIT base frame: its headlight (ambient only) and its world light
RB = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1.0]])
R2S_LIGHTS = [dict(dir=[0, 0, -1.0], ambient=0.55, diffuse=0.0, specular=0.0),
              dict(dir=(RB @ np.array([-0.19245009, -0.19245009, -0.96225045])).tolist(), ambient=0.0, diffuse=0.7,
                   specular=0.3)]
# the empty shell's sun (worlds/include/sun.xacro) and Isaac sky (export/usd/shells/empty_infra.usda)
SUN_DIR = (-0.5, 0.1, -0.9)
ISAAC_SUN = ('        color3f inputs:color = (0.8, 0.8, 0.8)\n        float inputs:intensity = 1000\n'
             '        float3 xformOp:rotateXYZ = (6.340192, 28.905619, 1.6356735)\n'
             '        double3 xformOp:translate = (0, 0, 10)\n'
             '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]\n')
ISAAC_SKY = '        color3f inputs:color = (0.3771, 0.7871, 2.2397)\n        float inputs:intensity = 600\n'


def log(msg):
    print(msg, file=sys.stderr, flush=True)


def assets_dir():
    return Path(os.path.expanduser(os.environ.get(ASSETS_ENV, '') or ASSETS_DEFAULT))


def _f(v, n=9):
    return ' '.join('%.*g' % (n, x) for x in np.ravel(v))


# --------------------------------------------------------------------------------------------------------- meshes
def decimate(mesh, faces):
    """(vertices, uv) per corner of the mesh decimated to `faces` faces; each corner takes the UV of the nearest
    source face (barycentric), so the texture stays where it was and seams split cleanly."""
    import trimesh
    from scipy.spatial import cKDTree
    uv = np.asarray(mesh.visual.uv)
    welded = trimesh.Trimesh(mesh.vertices, mesh.faces, process=False)
    welded.merge_vertices(merge_tex=True, merge_norm=True)  # decimating unwelded triangles tears holes
    low = welded.simplify_quadric_decimation(face_count=faces)
    tri = mesh.vertices[mesh.faces]
    _, near = cKDTree(tri.mean(1)).query(low.vertices[low.faces].mean(1), k=8)
    P = low.vertices[low.faces]
    best_err = np.full(len(P), np.inf)
    best_bc, best_f = np.zeros((len(P), 3, 3)), np.zeros(len(P), int)
    for k in range(near.shape[1]):
        T = tri[near[:, k]]
        bc = trimesh.triangles.points_to_barycentric(np.repeat(T, 3, axis=0), P.reshape(-1, 3)).reshape(-1, 3, 3)
        err = np.abs(bc - np.clip(bc, 0, 1)).sum((1, 2))
        better = err < best_err
        best_err[better], best_bc[better], best_f[better] = err[better], bc[better], near[better, k]
    out_uv = np.einsum('fcb,fbu->fcu', np.clip(best_bc, -0.5, 1.5), uv[mesh.faces[best_f]]).reshape(-1, 2)
    return P.reshape(-1, 3), out_uv, low


def write_textured_obj(path, corners, uv, mtl, material):
    lines = ['# real2sim visual, decimated (importers/real2sim_build.py)', 'mtllib %s' % mtl, 'usemtl %s' % material]
    lines += ['v %.7f %.7f %.7f' % tuple(v) for v in corners]
    lines += ['vt %.6f %.6f' % tuple(t) for t in uv]
    lines += ['f %d/%d %d/%d %d/%d' % (a, a, a + 1, a + 1, a + 2, a + 2) for a in range(1, len(corners) + 1, 3)]
    Path(path).write_text('\n'.join(lines) + '\n')


def write_mtl(path, material, png):
    Path(path).write_text('newmtl %s\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\nillum 1\nmap_Kd %s\n' % (material, png))


def write_obj(path, mesh):
    # vertex normals: gz's dartsim drops a submesh without them (an empty collision crashes gzserver)
    lines = ['v %.7f %.7f %.7f' % tuple(v) for v in mesh.vertices]
    lines += ['vn %.6f %.6f %.6f' % tuple(n) for n in mesh.vertex_normals]
    lines += ['f %d//%d %d//%d %d//%d' % tuple(np.repeat(f + 1, 2)) for f in mesh.faces]
    Path(path).write_text('\n'.join(lines) + '\n')


def small_hull(hull, max_verts=USD_MAX_HULL_VERTS):
    """The hull with at most max_verts vertices: support points of evenly spread directions and the axis extremes."""
    import trimesh
    if len(hull.vertices) <= max_verts:
        return hull
    keep = None
    for n in range(max_verts - 6, 2000, 4):
        k = np.arange(n) + 0.5
        phi, theta = np.arccos(1 - 2 * k / n), np.pi * (1 + 5 ** 0.5) * k
        dirs = np.vstack([np.c_[np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)],
                          np.eye(3), -np.eye(3)])
        hit = np.unique(np.argmax(hull.vertices @ dirs.T, axis=0))
        if len(hit) > max_verts:
            break
        keep = hit
    return trimesh.Trimesh(hull.vertices[keep], process=False).convex_hull


def usd_mesh(name, points, faces, indent, extra='', api='', counts=3):
    pad = ' ' * indent
    nf = len(faces) if counts == 3 else 1
    return (f'{pad}def Mesh "{name}"{api}\n{pad}{{\n'
            f'{pad}    int[] faceVertexCounts = [{", ".join([str(counts)] * nf)}]\n'
            f'{pad}    int[] faceVertexIndices = [{", ".join(str(int(i)) for i in np.ravel(faces))}]\n'
            f'{pad}    point3f[] points = [{", ".join("(%.6f, %.6f, %.6f)" % tuple(p) for p in points)}]\n'
            f'{pad}    uniform bool doubleSided = 1\n'
            f'{pad}    uniform token subdivisionScheme = "none"\n{extra}{pad}}}\n')


# --------------------------------------------------------------------------------------------------------- object
def read_object(xml_path):
    """real2sim's object xml: {visual, texture, parts, scale, contact, mass, inertial_pos, inertial_quat, inertia}."""
    import mujoco
    root = ET.parse(xml_path).getroot()
    base = Path(xml_path).parent
    meshes = {m.get('name'): m for m in root.find('asset').iter('mesh')}
    texture = next(t for t in root.find('asset').iter('texture'))
    visual, parts, contacts = None, [], set()
    for g in root.iter('geom'):
        m = meshes[g.get('mesh')]
        if g.get('contype') == '0' and g.get('conaffinity') == '0':
            visual = m
            continue
        parts.append(base / m.get('file'))
        contacts.add(tuple((k, g.get(k)) for k in ('condim', 'friction', 'solref', 'solimp')))
    if visual is None or not parts or len(contacts) != 1:
        raise RuntimeError('%s: expected one visual geom and collision parts sharing one contact' % xml_path)
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    b = int(np.argmax(model.body_mass))

    def num(v):
        return [float(x) for x in v.split()]
    c = dict(contacts.pop())
    return dict(visual=base / visual.get('file'), texture=base / texture.get('file'), parts=parts,
                scale=num(visual.get('scale', '1 1 1')), condim=int(c['condim']), friction=num(c['friction']),
                solref=num(c['solref']), solimp=num(c['solimp']), mass=float(model.body_mass[b]),
                inertial_pos=model.body_ipos[b].tolist(), inertial_quat=model.body_iquat[b].tolist(),
                inertia=model.body_inertia[b].tolist())


def build_object(name, e, out):
    import trimesh
    from PIL import Image
    e = read_object(assets_dir() / e['source'])
    scale = np.asarray(e['scale'], float) * np.ones(3)
    vis = trimesh.load(str(e['visual']), process=False, force='mesh')
    vis.apply_scale(scale)
    meshes = out / 'meshes'
    (meshes / 'collision').mkdir(parents=True, exist_ok=True)
    png = name + '.png'
    shutil.copyfile(e['texture'], meshes / png)
    corners, uv, _ = decimate(vis, VIS_FACES)
    write_textured_obj(meshes / (name + '_vis.obj'), corners, uv, name + '.mtl', name)
    write_mtl(meshes / (name + '.mtl'), name, png)
    parts = []
    for p in e['parts']:
        part = trimesh.load(str(p), process=False, force='mesh')
        part.apply_scale(scale)
        parts.append(part.convex_hull)
        write_obj(meshes / 'collision' / ('%s_%03d.obj' % (name, len(parts) - 1)), parts[-1])
    (out / (name + '.xml')).write_text(object_mjcf(name, e, len(parts)))
    (out / 'model.sdf').write_text(object_sdf(name, e, len(parts)))
    (out / 'model.config').write_text(model_config(name, 'real2sim %s (cup -> plate run_01 contact)' % name))
    tex = np.asarray(Image.open(meshes / png).convert('RGB'))
    (out / (name + '.usda')).write_text(object_usda(name, e, vis, tex, parts))
    log('%s: visual %d faces, %d collision parts' % (name, len(corners) // 3, len(parts)))
    return len(parts)


def object_mjcf(name, e, n_parts):
    m = ET.Element('mujoco', model=name)
    ET.SubElement(m, 'compiler', angle='radian')
    asset = ET.SubElement(m, 'asset')
    ET.SubElement(asset, 'texture', name=name + '_tex', type='2d', file='meshes/%s.png' % name)
    ET.SubElement(asset, 'material', name=name + '_mat', texture=name + '_tex')
    ET.SubElement(asset, 'mesh', name=name + '_vis', file='meshes/%s_vis.obj' % name)
    for i in range(n_parts):
        ET.SubElement(asset, 'mesh', name='%s_c%d' % (name, i), file='meshes/collision/%s_%03d.obj' % (name, i))
    body = ET.SubElement(ET.SubElement(m, 'worldbody'), 'body', name=name)
    ET.SubElement(body, 'freejoint', name=name + '_joint')
    ET.SubElement(body, 'inertial', pos=_f(e['inertial_pos']), quat=_f(e['inertial_quat']), mass='%.9g' % e['mass'],
                  diaginertia=_f(e['inertia']))
    contact = dict(condim=str(e['condim']), friction=_f(e['friction'], 6), solref=_f(e['solref'], 6),
                   solimp=_f(e['solimp'], 6))
    if priority_of(e['friction'][0]):  # the lower friction wins a floor contact (export.mjcf_postprocess)
        contact['priority'] = str(priority_of(e['friction'][0]))
    for i in range(n_parts):
        ET.SubElement(body, 'geom', dict(name='%s_c%d' % (name, i), type='mesh', mesh='%s_c%d' % (name, i), group='0',
                                         rgba='0.5 0.5 0.5 0', **contact))
    ET.SubElement(body, 'geom', name=name + '_vis', type='mesh', mesh=name + '_vis', material=name + '_mat',
                  group='1', contype='0', conaffinity='0', mass='0')
    ET.indent(m)
    return ET.tostring(m, encoding='unicode') + '\n'


def quat_rpy(wxyz):
    from scipy.spatial.transform import Rotation
    w, x, y, z = wxyz
    return Rotation.from_quat([x, y, z, w]).as_euler('xyz')


def object_sdf(name, e, n_parts):
    i = e['inertia']
    mu = e['friction'][0]
    coll = ''.join(
        f'      <collision name="c{k:03d}">\n'
        f'        <geometry><mesh><uri>meshes/collision/{name}_{k:03d}.obj</uri></mesh></geometry>\n'
        f'        <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode><bullet><friction>{mu}</friction>'
        f'<friction2>{mu}</friction2></bullet></friction></surface>\n'
        f'      </collision>\n' for k in range(n_parts))
    return (f'<?xml version="1.0"?>\n<!-- real2sim://{name} (importers/real2sim_build.py) -->\n'
            f'<sdf version="1.9">\n  <model name="{name}">\n    <link name="body">\n'
            f'      <inertial>\n'
            f'        <pose>{_f(e["inertial_pos"])} {_f(quat_rpy(e["inertial_quat"]))}</pose>\n'
            f'        <mass>{e["mass"]:.9g}</mass>\n'
            f'        <inertia><ixx>{i[0]:.9g}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{i[1]:.9g}</iyy><iyz>0</iyz>'
            f'<izz>{i[2]:.9g}</izz></inertia>\n      </inertial>\n'
            f'      <visual name="visual">\n'
            f'        <geometry><mesh><uri>meshes/{name}_vis.obj</uri></mesh></geometry>\n'
            f'      </visual>\n{coll}    </link>\n  </model>\n</sdf>\n')


def model_config(name, description):
    return (f'<?xml version="1.0"?>\n<model>\n  <name>{name}</name>\n  <version>1.0</version>\n'
            f'  <sdf version="1.9">model.sdf</sdf>\n  <author><name>AIRoA yubi-real2sim</name></author>\n'
            f'  <description>{description}; {LICENSE}</description>\n</model>\n')


def object_usda(name, e, vis, tex, parts):
    """Isaac Sim: vertex-coloured visual (no texture lookup), convex-hull parts, mass / inertia of the manifest."""
    _, _, low = decimate(vis, USD_VIS_FACES)
    from scipy.spatial import cKDTree
    uv = np.asarray(vis.visual.uv)
    px = np.clip((uv[:, 0] % 1.0) * (tex.shape[1] - 1), 0, tex.shape[1] - 1).astype(int)
    py = np.clip((1.0 - uv[:, 1] % 1.0) * (tex.shape[0] - 1), 0, tex.shape[0] - 1).astype(int)
    colour = tex[py, px].astype(float) / 255.0
    _, near = cKDTree(vis.vertices).query(low.vertices)
    c = colour[near]
    lin = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)  # sRGB -> linear displayColor
    colours = ', '.join('(%.4f, %.4f, %.4f)' % tuple(v) for v in lin)
    colour_attr = (f'                    color3f[] primvars:displayColor = [{colours}] (\n'
                   '                        interpolation = "vertex"\n                    )\n'
                   '                    bool primvars:doNotCastShadows = 1\n')
    r = TORSIONAL_PATCH_RADIUS
    mu = e['friction'][0]
    qw, qx, qy, qz = e['inertial_quat']
    com, inertia = e['inertial_pos'], e['inertia']
    text = ('#usda 1.0\n(\n'
            f'    defaultPrim = "{name}"\n    metersPerUnit = 1\n    upAxis = "Z"\n)\n\n'
            f'def Xform "{name}"\n{{\n'
            '    def Xform "body" (\n'
            '        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]\n    )\n    {\n'
            f'        float physics:mass = {e["mass"]:.9g}\n'
            f'        point3f physics:centerOfMass = ({com[0]:.9g}, {com[1]:.9g}, {com[2]:.9g})\n'
            f'        float3 physics:diagonalInertia = ({inertia[0]:.9g}, {inertia[1]:.9g}, {inertia[2]:.9g})\n'
            f'        quatf physics:principalAxes = ({qw:.9g}, {qx:.9g}, {qy:.9g}, {qz:.9g})\n\n'
            '        def Xform "visual"\n        {\n            def Scope "geometry"\n            {\n'
            + usd_mesh('node', low.vertices, low.faces, 16, colour_attr) +
            '            }\n        }\n\n'
            '        def Xform "collision"\n        {\n            uniform token purpose = "guide"\n\n'
            '            def Scope "geometry" (\n                prepend apiSchemas = ["MaterialBindingAPI"]\n'
            '            )\n            {\n'
            f'                rel material:binding:physics = </{name}/Looks/Physics>\n')
    for k, part in enumerate(parts):
        h = small_hull(part)
        text += usd_mesh(
            f'part_{k}', h.vertices, h.faces, 16,
            '                    uniform token physics:approximation = "convexHull"\n'
            f'                    float physxCollision:minTorsionalPatchRadius = {r}\n'
            f'                    float physxCollision:torsionalPatchRadius = {r}\n',
            ' (\n                    prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", '
            '"PhysxCollisionAPI"]\n                )')
    text += ('            }\n        }\n    }\n\n    def Scope "Looks"\n    {\n'
             '        def Material "Physics" (\n            prepend apiSchemas = ["PhysicsMaterialAPI"]\n        )\n'
             f'        {{\n            float physics:staticFriction = {mu}\n'
             f'            float physics:dynamicFriction = {mu}\n'
             '            float physics:restitution = 0\n        }\n    }\n}\n')
    return text


# ----------------------------------------------------------------------------------------------------------- room
def room_quads(src, e=ROOM):
    """[(name, corners (4, 3), png, usd png)]: floor, workspace patch, walls, ceiling; corners 0..3 = image
    bottom-left, bottom-right, top-right, top-left."""
    quads = []
    f = json.loads((src / 'rug_floor.json').read_text())
    (x0, x1), (y0, y1) = f['x_range'], f['y_range']
    z = e['floor_z']  # texture rows: row 0 = x max, col 0 = y max -> image left = y max, top = x max
    quads.append(('floor', [(x0, y1, z), (x0, y0, z), (x1, y0, z), (x1, y1, z)], e['floor_png'], e['usd_floor_png']))
    p = json.loads((src / 'floor_patch.json').read_text())
    (x0, x1), (y0, y1) = p['x_range'], p['y_range']
    z = e['patch_z']
    quads.append(('patch', [(x0, y1, z), (x0, y0, z), (x1, y0, z), (x1, y1, z)], e['patch_png'], e['patch_png']))
    room = json.loads((src / 'room.json').read_text())
    for name, w in room['walls'].items():
        O, U, V = (np.array(w[k], float) for k in ('O', 'U', 'V'))
        png = 'room_%s.png' % name
        quads.append((name, [O, O + U * w['lu'], O + U * w['lu'] + V * w['lv'], O + V * w['lv']], png, png))
    return quads, np.array(room.get('centre', (0, 0, 0)), float)


def light_gain(normal):
    n = np.asarray(normal, float)
    return sum(L['ambient'] + L['diffuse'] * max(0.0, float(n @ -np.asarray(L['dir']))) for L in R2S_LIGHTS)


def build_room(name, e, out, asset_root):
    src = Path(asset_root) / e['source']
    quads, centre = room_quads(src)
    tex = out / 'textures'
    tex.mkdir(parents=True, exist_ok=True)
    for _, _, png, usd_png in quads:
        for p in {png, usd_png}:
            shutil.copyfile(src / p, tex / p)
    (out / (name + '.xml')).write_text(room_mjcf(name, quads, centre))
    (out / (name + '.usda')).write_text(room_usda(name, quads))
    meshes = out / 'meshes'
    meshes.mkdir(exist_ok=True)
    for q, corners, png, _ in quads:
        c = np.asarray(corners, float)
        uv = np.array([[0, 0], [1, 0], [1, 1], [0, 0], [1, 1], [0, 1]])
        write_textured_obj(meshes / (q + '.obj'), c[[0, 1, 2, 0, 2, 3]], uv, q + '.mtl', q)
        write_mtl(meshes / (q + '.mtl'), q, '../textures/' + png)
    (out / 'model.sdf').write_text(room_sdf(name, quads))
    (out / 'model.config').write_text(model_config(name, 'real2sim run_01 room baked from its 3DGS scene (visual)'))
    log('%s: %d surfaces' % (name, len(quads)))
    return len(quads)


def room_mjcf(name, quads, centre):
    """Static body: real2sim's run_01 lights and one textured quad per surface whose rendered colour equals its texture
    under those lights (emission fills up to 1, or the texture is dimmed when the light gain is above 1)."""
    m = ET.Element('mujoco', model=name)
    ET.SubElement(m, 'compiler', angle='radian')
    asset = ET.SubElement(m, 'asset')
    body = ET.SubElement(ET.SubElement(m, 'worldbody'), 'body', name=name)
    for i, L in enumerate(R2S_LIGHTS):
        ET.SubElement(body, 'light', name='%s_light_%d' % (name, i), directional='true', castshadow='false',
                      pos='0 0 3', dir=_f(L['dir'], 6), ambient=_f([L['ambient']] * 3, 6),
                      diffuse=_f([L['diffuse']] * 3, 6), specular=_f([L['specular']] * 3, 6))
    for q, corners, png, _ in quads:
        c = np.asarray(corners, float)
        nrm = np.cross(c[1] - c[0], c[3] - c[0])
        if nrm @ (centre - c[0]) < 0 and q not in ('floor', 'patch'):
            nrm = -nrm  # walls: the normal toward the room
        g = light_gain(nrm / np.linalg.norm(nrm))
        emission, rgba = (1.0 - g, 1.0) if g <= 1.0 else (0.0, 1.0 / g)
        n = '%s_%s' % (name, q)
        ET.SubElement(asset, 'texture', name=n + '_tex', type='2d', file='textures/' + png)
        ET.SubElement(asset, 'material', name=n + '_mat', texture=n + '_tex', emission='%.4f' % emission,
                      specular='0', shininess='0', reflectance='0', rgba='%.4f %.4f %.4f 1' % (rgba, rgba, rgba))
        ET.SubElement(asset, 'mesh', name=n + '_mesh', vertex=_f(c, 7), face='0 1 2 0 2 3',
                      texcoord='0 1 1 1 1 0 0 0', inertia='shell')  # MuJoCo: v = 0 is the image top
        ET.SubElement(body, 'geom', name=n, type='mesh', mesh=n + '_mesh', material=n + '_mat', contype='0',
                      conaffinity='0', group='1', mass='0')
    ET.indent(m)
    return ET.tostring(m, encoding='unicode') + '\n'


def room_usda(name, quads):
    """Unlit (emissive) surfaces that cast no shadows, no ceiling (it shut out the sun); the empty shell's sun and
    sky dome, so the room keeps its look on a shell without them."""
    text = (f'#usda 1.0\n(\n    defaultPrim = "{name}"\n    metersPerUnit = 1\n    upAxis = "Z"\n)\n\n'
            f'def Xform "{name}"\n{{\n')
    looks = ''
    for q, corners, _, png in quads:
        if q == 'ceiling':
            continue
        extra = ('        texCoord2f[] primvars:st = [(0, 0), (1, 0), (1, 1), (0, 1)] (\n'
                 '            interpolation = "vertex"\n        )\n'
                 '        bool primvars:doNotCastShadows = 1\n'
                 f'        rel material:binding = </{name}/Looks/{q}>\n')
        text += usd_mesh(q, np.asarray(corners, float), [0, 1, 2, 3], 4, extra,
                         ' (\n        prepend apiSchemas = ["MaterialBindingAPI"]\n    )', counts=4)
        looks += (f'        def Material "{q}"\n        {{\n'
                  f'            token outputs:surface.connect = </{name}/Looks/{q}/surface.outputs:surface>\n'
                  f'            def Shader "surface"\n            {{\n'
                  '                uniform token info:id = "UsdPreviewSurface"\n'
                  '                color3f inputs:diffuseColor = (0, 0, 0)\n'
                  f'                color3f inputs:emissiveColor.connect = </{name}/Looks/{q}/tex.outputs:rgb>\n'
                  '                float inputs:roughness = 1\n'
                  '                color3f inputs:specularColor = (0, 0, 0)\n'
                  '                int inputs:useSpecularWorkflow = 1\n                token outputs:surface\n'
                  '            }\n'
                  f'            def Shader "tex"\n            {{\n'
                  '                uniform token info:id = "UsdUVTexture"\n'
                  f'                asset inputs:file = @./textures/{png}@\n'
                  '                token inputs:sourceColorSpace = "sRGB"\n'
                  f'                float2 inputs:st.connect = </{name}/Looks/{q}/st.outputs:result>\n'
                  '                float3 outputs:rgb\n            }\n'
                  f'            def Shader "st"\n            {{\n'
                  '                uniform token info:id = "UsdPrimvarReader_float2"\n'
                  '                token inputs:varname = "st"\n                float2 outputs:result\n'
                  '            }\n        }\n')
    text += f'    def DistantLight "sun"\n    {{\n{ISAAC_SUN}    }}\n\n'
    text += f'    def DomeLight "sky"\n    {{\n{ISAAC_SKY}    }}\n\n'
    text += '    def Scope "Looks"\n    {\n' + looks + '    }\n}\n'
    return text


def room_sdf(name, quads):
    vis = ''.join(f'      <visual name="{q}">\n'
                  f'        <geometry><mesh><uri>meshes/{q}.obj</uri></mesh></geometry>\n'
                  f'        <cast_shadows>false</cast_shadows>\n      </visual>\n' for q, *_ in quads if q != 'ceiling')
    return (f'<?xml version="1.0"?>\n<!-- real2sim://{name} (importers/real2sim_build.py): visual only -->\n'
            f'<sdf version="1.9">\n  <model name="{name}">\n    <static>true</static>\n    <link name="link">\n'
            f'{vis}    </link>\n  </model>\n</sdf>\n')


# ---------------------------------------------------------------------------------------------------------- build
def build(name, root=None):
    """Build one model from its recipe into <cache>/<name>/; records real2sim.json and returns its data."""
    imp = real2sim.IMPORTER
    e = imp.entry(name)
    root = Path(root) if root else imp.cache_root()
    out = imp.model_dir(name, root)
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    if e['kind'] == 'object':
        build_object(name, e, out)
        mj = sim_checks.check_mjcf(out / (name + '.xml'))
    elif e['kind'] == 'room':
        build_room(name, e, out, root.parent)
        mj = check_static_mjcf(out / (name + '.xml'))
    else:
        raise ValueError('%s: unknown kind %r' % (name, e['kind']))
    status = {'gz': sim_checks.check_sdf(out / 'model.sdf'), 'mujoco': mj, 'isaac': check_usd(out / (name + '.usda'))}
    src = root.parent / e['source'] if e['kind'] == 'room' else assets_dir() / e['source']
    data = {'name': name, 'recipe': imp.recipe(e), 'source': str(src),
            'license': LICENSE, 'generated': datetime.date.today().isoformat(), 'status': status}
    (out / imp.info_file).write_text(json.dumps(data, indent=2) + '\n')
    log('%s: %s' % (name, ', '.join('%s %s' % kv for kv in sorted(status.items()))))
    return data


def check_static_mjcf(path):
    try:
        import mujoco
        mujoco.MjModel.from_xml_path(str(path))
        return 'ok'
    except ImportError:
        return 'failed: mujoco not installed in the importer python'
    except Exception as exc:
        return 'failed: %s' % str(exc).splitlines()[0][:200]


def check_usd(path):
    try:
        from pxr import Usd
    except ImportError:
        return 'ok (unchecked: no pxr)'
    stage = Usd.Stage.Open(str(path))
    if stage is None or not stage.GetDefaultPrim():
        return 'failed: USD does not open or has no default prim'
    return 'ok'
