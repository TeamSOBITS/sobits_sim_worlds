"""MuJoCo world of a layout (ADR 0006): the exported shell MJCF plus each layout model's exported MJCF at its pose.

  compose(layout.load('rcw2026_arena'), 'export/mjcf/shells/rcw2026_arena_infra/rcw2026_arena_infra.xml')  # shell MJCF

A static model keeps its bodies fixed (no free joint, like sdf2mjcf exports a static <include>), a dynamic model
keeps its free joint, or gets one when the model itself is static (its exported inertial is kept); a model with
joints and no free joint is anchored by its own SDF (articulated furniture) and gets none. A model's names
are prefixed "<entity>/" (its free joint becomes <entity>_joint) and its
asset files are written relative to the output's meshdir / texturedir, so the composed file can move with the export.
Only the standard library is needed.
"""
import os
import xml.etree.ElementTree as ET

from sobits_sim_worlds import geometry
from sobits_sim_worlds.assets import fuel
from sobits_sim_worlds.importers import primitive, simready, toxsam
from sobits_sim_worlds.worldgen.compose import model_name as exported_model


# MuJoCo writes quaternions (w, x, y, z); the maths is geometry's (x, y, z, w)

def absolutize_files(model, model_path):
    """Asset files of an MJCF relative to its own meshdir / texturedir made absolute (absolute paths ignore the
    dirs of the file they end up in)."""
    rdir = os.path.dirname(os.path.abspath(model_path))
    comp = model.find('compiler')
    get = (lambda k: comp.get(k)) if comp is not None else (lambda k: None)
    asset = get('assetdir') or ''
    dirs = {'mesh': get('meshdir') or asset, 'hfield': get('meshdir') or asset,
            'skin': get('meshdir') or asset, 'texture': get('texturedir') or asset}
    for e in model.iter():
        f = e.get('file')
        if f and not os.path.isabs(f):
            e.set('file', os.path.normpath(os.path.join(rdir, dirs.get(e.tag, ''), f)))


def _prefix(e, attrs, prefix):
    for a in attrs:
        if e.get(a):
            e.set(a, prefix + e.get(a))


def _section(root, tag, before=('worldbody',)):
    """root's <tag>, created in front of the first of `before` present when missing."""
    dst = root.find(tag)
    if dst is None:
        anchor = next(root.find(t) for t in before if root.find(t) is not None)
        dst = ET.Element(tag)
        root.insert(list(root).index(anchor), dst)
    return dst


def models_dir_of(shell_path):
    """<asset root>/mjcf/models next to <asset root>/mjcf/<dir>/<shell>.xml."""
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(shell_path))), 'models')


def model_file(model, models_dir):
    """MJCF of a layout model: <models_dir>/<m>/<m>.xml, or a simready://<asset> (ADR 0004), toxsam://<name>
    (ADR 0005) or primitive uri, fetched and converted on first use into the asset root that holds models_dir."""
    for importer, match in ((simready, simready.is_simready), (toxsam, toxsam.is_toxsam),
                            (primitive, primitive.is_primitive)):
        if match(model):
            return str(importer.ensure(model, 'mujoco', os.path.dirname(os.path.dirname(os.path.abspath(models_dir)))))
    return os.path.join(models_dir, model, model + '.xml')


def quat_rpy(roll, pitch, yaw):
    return geometry.to_wxyz(geometry.quat_from_rpy(roll, pitch, yaw))


def quat_mul(a, b):
    return geometry.to_wxyz(geometry.qmul(geometry.from_wxyz(a), geometry.from_wxyz(b)))


def rotate(q, v):
    return geometry.rotate(geometry.from_wxyz(q), v)


def conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def model_pose(model_xml, uri):
    """(x, y, z, roll, pitch, yaw) of the model's own top-level <pose> in its model.sdf (zeros when none).

    sdf2mjcf bakes it into the exported model's bodies, while an <include> pose replaces it (SDFormat), so the
    composer takes it out again. model.sdf: next to the MJCF (simready / toxsam builds) or the model:// dir."""
    candidates = [os.path.join(os.path.dirname(model_xml), 'model.sdf')]
    if uri.startswith('model://') and not fuel.is_fuel(uri):
        from sobits_sim_worlds.assets.sdf_models import model_roots
        name = uri[len('model://'):].strip('/')
        candidates = [os.path.join(str(r), name, 'model.sdf') for r in model_roots()] + candidates
    elif fuel.is_fuel(uri):
        from sobits_sim_worlds.assets.sdf_models import resolve_uri
        candidates = [str(resolve_uri(uri, download=False))] + candidates
    for path in candidates:
        if os.path.isfile(path):
            model = ET.parse(path).getroot().find('model')
            return tuple(geometry.parse_pose(model.findtext('pose') if model is not None else None))
    return (0.0,) * 6


def _fmt(vals):
    return ' '.join('%.9g' % v for v in vals)


def place_model(model_path, entity, pose, static, shared=None, own_pose=(0.0,) * 6):
    """(bodies, assets, default classes) of one exported single-model MJCF placed at pose (a layout pose dict).

    Body, geom and joint names are prefixed "<entity>/"; assets and default classes "<model>/", once per model:
    shared (a set) holds the models already added, whose assets and classes are then not returned again.
    own_pose: the model's own <pose> (model_pose), which the export baked in and the layout pose replaces."""
    model = ET.parse(model_path).getroot()
    absolutize_files(model, model_path)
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
    qm = conj(quat_rpy(*own_pose[3:]))                     # inverse of the model's own pose
    tm = tuple(-v for v in rotate(qm, own_pose[:3]))
    for b in bodies:
        for e in list(b.iter()):
            if e.tag == 'freejoint' or (e.tag == 'joint' and e.get('type') == 'free'):
                if static:
                    parent = next(x for x in b.iter() if e in list(x))
                    parent.remove(e)
                else:
                    e.set('name', entity + '_joint')
            else:
                _prefix(e, ('name',), p)
            _prefix(e, ('material', 'mesh', 'class', 'childclass', 'hfield'), mp)
        pos = [float(v) for v in b.get('pos', '0 0 0').split()]
        quat = [float(v) for v in b.get('quat', '1 0 0 0').split()]
        local = [t + r for t, r in zip(tm, rotate(qm, pos))]
        world_pos = [t + r for t, r in zip(t0, rotate(q0, local))]
        b.set('pos', _fmt(world_pos))
        b.set('quat', _fmt(quat_mul(q0, quat_mul(qm, quat))))
    free = any(e.tag == 'freejoint' or (e.tag == 'joint' and e.get('type') == 'free') for b in bodies for e in b.iter())
    # A model with joints and no free joint is anchored to the world by its own SDF (a fixed joint from world: the
    # washing machine, a layout's articulated: furniture): it stays where it is and its joints move.
    anchored = not free and any(e.tag == 'joint' for b in bodies for e in b.iter())
    if not static and not free and not anchored:  # a static model placed dynamic (an include with <static>0</static>)
        if len(bodies) != 1:
            raise ValueError('%s: a static model made dynamic needs one top-level body, not %d'
                             % (model_path, len(bodies)))
        bodies[0].insert(0, ET.Element('freejoint', name=entity + '_joint'))
    if len(bodies) == 1:
        bodies[0].set('name', entity)
    if shared is not None:
        if mp in shared:
            return bodies, [], []
        shared.add(mp)
    for a in assets:
        _prefix(a, ('name', 'texture', 'class'), mp)
    classes = []
    mdef = model.find('default')
    for cls in (mdef if mdef is not None else []):
        if cls.tag == 'default':
            for d in cls.iter('default'):
                _prefix(d, ('class',), mp)
            classes.append(cls)
    return bodies, assets, classes


def spawnable(model_path, uri, out_dir, static=False):
    """MJCF that mujoco_sim_server spawns for an exported model (written to out_dir/<model>.xml when the model is
    newer): its bodies at the model's origin (the export baked in the model's own <pose>, which a spawn pose
    replaces, as a layout include does) and a free joint, unless it has one or its own joints anchor it; asset files
    absolute. static: out_dir/<model>_static.xml without free joints (fixed where it is spawned, as a static model
    of a world). Returns the written path."""
    out = os.path.join(out_dir, os.path.splitext(os.path.basename(model_path))[0] + ('_static' if static else '')
                       + '.xml')
    if os.path.isfile(out) and os.path.getmtime(out) >= os.path.getmtime(model_path):
        return out
    model = ET.parse(model_path).getroot()
    absolutize_files(model, model_path)
    bodies = [b for b in model.find('worldbody') if b.tag == 'body']
    if not bodies:
        raise ValueError('%s has no body' % model_path)
    own = model_pose(model_path, uri)
    qm = conj(quat_rpy(*own[3:]))
    tm = tuple(-v for v in rotate(qm, own[:3]))
    for b in bodies:
        pos = [float(v) for v in b.get('pos', '0 0 0').split()]
        quat = [float(v) for v in b.get('quat', '1 0 0 0').split()]
        b.set('pos', _fmt([t + r for t, r in zip(tm, rotate(qm, pos))]))
        b.set('quat', _fmt(quat_mul(qm, quat)))
    if static:
        for b in bodies:
            for parent in list(b.iter()):
                for e in [e for e in parent if e.tag == 'freejoint' or (e.tag == 'joint' and e.get('type') == 'free')]:
                    parent.remove(e)
    joints = [e for b in bodies for e in b.iter() if e.tag in ('joint', 'freejoint')]
    free = any(e.tag == 'freejoint' or e.get('type') == 'free' for e in joints)
    if not free and not joints and not static:
        if len(bodies) != 1:
            raise ValueError('%s: a spawned model needs one top-level body, not %d' % (model_path, len(bodies)))
        bodies[0].insert(0, ET.Element('freejoint'))
    ET.indent(model, space='  ')
    os.makedirs(out_dir, exist_ok=True)
    tmp = out + '.tmp'
    ET.ElementTree(model).write(tmp)
    os.replace(tmp, out)
    return out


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
    absolutize_files(world, shell_path)
    world.set('model', lay.name)
    models_dir = models_dir or models_dir_of(shell_path)
    wb = world.find('worldbody')
    taken = {b.get('name') for b in world.iter('body')}
    shared = set()
    for m in lay.models:
        uri = m['uri']
        model = exported_model(uri) or uri  # model:// and Fuel: exported; simready / toxsam: built
        if m['name'] in taken:
            raise ValueError('layout model %r is already a body of the shell' % m['name'])
        path = model_file(model, models_dir)
        bodies, assets, classes = place_model(path, m['name'], m['pose'], m['static'], shared, model_pose(path, uri))
        if classes:
            _section(world, 'default', ('asset', 'worldbody')).extend(classes)
        if assets:
            _section(world, 'asset').extend(assets)
        wb.extend(bodies)
    relativize(world, out_path)
    ET.indent(world, space='  ')
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    ET.ElementTree(world).write(out_path)
    return out_path
