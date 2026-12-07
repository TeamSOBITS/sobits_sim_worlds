"""MuJoCo world of a layout (ADR 0006): the exported shell MJCF plus each layout model's exported MJCF at its pose.

  compose(layout.load('rcw2026_arena'), 'export/mjcf/rcw2026_arena/rcw2026_arena.xml')  # the shell's MJCF

A static model keeps its bodies fixed (no free joint, like sdf2mjcf exports a static <include>), a dynamic model
keeps its free joint. A model's names are prefixed "<entity>/" (its free joint becomes <entity>_joint, as for the
pool objects of mujoco.scene) and its asset files are written relative to the output's meshdir / texturedir, so the
composed file can move with the export. Only the standard library is needed.
"""
import math
import os
import xml.etree.ElementTree as ET

from sobits_sim_worlds.mujoco import scene as mscene


def quat_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def rotate(q, v):
    w, x, y, z = quat_mul(quat_mul(q, (0.0,) + tuple(v)), (q[0], -q[1], -q[2], -q[3]))
    return (x, y, z)


def _fmt(vals):
    return ' '.join('%.9g' % v for v in vals)


def place_model(model_path, entity, pose, static, shared=None):
    """(bodies, assets, default classes) of one exported single-model MJCF placed at pose (a layout pose dict).

    Body, geom and joint names are prefixed "<entity>/"; assets and default classes "<model>/", once per model:
    shared (a set) holds the models already added, whose assets and classes are then not returned again."""
    model = ET.parse(model_path).getroot()
    mscene.absolutize_robot_files(model, model_path)
    bodies = [b for b in model.find('worldbody') if b.tag == 'body']
    if not bodies:
        raise ValueError('%s has no body' % model_path)
    used = {e.get(a) for b in bodies for e in b.iter() for a in ('material', 'mesh', 'hfield') if e.get(a)}
    masset = model.find('asset')
    masset = list(masset) if masset is not None else []
    assets = [a for a in masset if a.tag != 'texture' and a.get('name') in used]
    textures = {a.get('texture') for a in assets}
    assets = [a for a in masset if a.tag == 'texture' and a.get('name') in textures] + assets
    p = entity + '/'
    mp = os.path.splitext(os.path.basename(model_path))[0] + '/'
    q0 = quat_rpy(pose['roll'], pose['pitch'], pose['yaw'])
    t0 = (pose['x'], pose['y'], pose['z'])
    for b in bodies:
        for e in list(b.iter()):
            if e.tag == 'freejoint' or (e.tag == 'joint' and e.get('type') == 'free'):
                if static:
                    parent = next(x for x in b.iter() if e in list(x))
                    parent.remove(e)
                else:
                    e.set('name', entity + '_joint')
            else:
                mscene._prefix(e, ('name',), p)
            mscene._prefix(e, ('material', 'mesh', 'class', 'childclass', 'hfield'), mp)
        pos = [float(v) for v in b.get('pos', '0 0 0').split()]
        quat = [float(v) for v in b.get('quat', '1 0 0 0').split()]
        world_pos = [t + r for t, r in zip(t0, rotate(q0, pos))]
        b.set('pos', _fmt(world_pos))
        b.set('quat', _fmt(quat_mul(q0, quat)))
    if len(bodies) == 1:
        bodies[0].set('name', entity)
    if shared is not None:
        if mp in shared:
            return bodies, [], []
        shared.add(mp)
    for a in assets:
        mscene._prefix(a, ('name', 'texture', 'class'), mp)
    classes = []
    mdef = model.find('default')
    for cls in (mdef if mdef is not None else []):
        if cls.tag == 'default':
            for d in cls.iter('default'):
                mscene._prefix(d, ('class',), mp)
            classes.append(cls)
    return bodies, assets, classes


def relativize(root, out_path):
    """Absolute asset files of root made relative to out_path's meshdir / texturedir."""
    out_dir = os.path.dirname(os.path.abspath(out_path))
    comp = root.find('compiler')
    get = (lambda k: comp.get(k)) if comp is not None else (lambda k: None)
    asset = get('assetdir') or ''
    dirs = {'mesh': get('meshdir') or asset, 'hfield': get('meshdir') or asset, 'skin': get('meshdir') or asset,
            'texture': get('texturedir') or asset}
    for e in root.iter():
        f = e.get('file')
        if f and os.path.isabs(f):
            e.set('file', os.path.relpath(f, os.path.join(out_dir, dirs.get(e.tag, ''))))


def compose(lay, shell_path, out_path, models_dir=None):
    """Write the world MJCF of layout `lay` to out_path: shell_path (the shell's exported MJCF) plus its models
    (<models_dir>/<m>/<m>.xml, or simready:// / toxsam:// uris built on first use). Returns out_path."""
    world = ET.parse(shell_path).getroot()
    mscene.absolutize_robot_files(world, shell_path)
    world.set('model', lay.name)
    models_dir = models_dir or mscene.pool_models_dir(shell_path)
    wb = world.find('worldbody')
    taken = {b.get('name') for b in world.iter('body')}
    shared = set()
    for m in lay.models:
        uri = m['uri']
        model = uri[len('model://'):].strip('/') if uri.startswith('model://') else uri
        if m['name'] in taken:
            raise ValueError('layout model %r is already a body of the shell' % m['name'])
        path = mscene.model_file(model, models_dir)
        bodies, assets, classes = place_model(path, m['name'], m['pose'], m['static'], shared)
        if classes:
            mscene._section(world, 'default', ('asset', 'worldbody')).extend(classes)
        if assets:
            mscene._section(world, 'asset').extend(assets)
        wb.extend(bodies)
    relativize(world, out_path)
    ET.indent(world, space='  ')
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    ET.ElementTree(world).write(out_path)
    return out_path
