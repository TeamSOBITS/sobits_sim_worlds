"""End effectors attached to a robot at launch (standard library + PyYAML: runs in the ROS container).

Robots are exported without end effectors and every end effector once per mount side, alone (urdf2usd_ros
export_end_effectors.py; import_robot_assets.py copies them to <fmt>/robots/<robot>/ and
<fmt>/end_effectors/<type>_<side>/). The robot's manifest gives its flange per mount and end-effector type (parent
link and pose, from its own xacro), the end effector's manifest its root and ROS nodes. compose() writes the robot
with its end effectors to <fmt>/robots/<robot>/composed/<combination>/; the simulators load it like any robot.

  mjcf: the end effector's top body goes under the parent body at the flange, without its free joint; its assets,
        contacts, equalities, actuators, sensors and tendons are appended, and every body pair is excluded
        (robots are exported without self-collision).
  usd:  the end effector is referenced under the parent link at flange * inverse(its root in its file); its
        articulation-root schemas are deleted and a fixed joint (the URDF joint name) adds it to the robot's
        articulation; its control graphs are off, its ROS nodes take the robot namespace and its controllers are
        merged into the controller YAML next to the composed layer.
Sensors (urdf2usd_ros sensor_mounts, <fmt>/end_effectors/<type>_<mount>/) compose the same way; one without a body
(Xforms only) is referenced at its flange * inverse(its root in its file) without a joint.
"""
import json
import math
import os
from pathlib import Path

import yaml

import xml.etree.ElementTree as ET
try:
    from defusedxml.ElementTree import parse as parse_xml
except ImportError:  # our own exported files only
    parse_xml = ET.parse

from sobits_sim_worlds.assets import layout
from sobits_sim_worlds.geometry import qconj, qmul, quat_from_rpy, rotate, to_wxyz

MJCF_SECTIONS = ('asset', 'contact', 'equality', 'actuator', 'sensor', 'tendon')
ROOT_SCHEMAS = ('PhysicsArticulationRootAPI', 'NewtonArticulationRootAPI', 'PhysxArticulationAPI')
EXT = {'usd': '.usd', 'mjcf': '.xml'}
NONE = ('', 'none', None)


def manifest(path):
    """<asset>.manifest.json next to an exported robot or end effector."""
    with open(os.path.splitext(str(path))[0] + '.manifest.json') as f:
        return json.load(f)


def ee_file(root, fmt, flange):
    """The module exported for a mount: <fmt>/end_effectors/<its export dir: type_side, type_mount>/<its file>."""
    asset = Path(flange['asset'])
    return Path(root) / fmt / 'end_effectors' / asset.parent.name / (asset.stem + EXT[fmt])


def compose(root, fmt, robot, choice, namespace):
    """Path of robot with {mount: end-effector type} in fmt ('usd' or 'mjcf'); the exported robot when all are none."""
    base = Path(root) / layout.robot_file(fmt, robot)
    picked = {m: e for m, e in choice.items() if e not in NONE}
    if not picked:
        return str(base)
    mounts = manifest(base).get('mounts') or {}
    parts = []
    for mount, ee in sorted(picked.items()):
        flange = (mounts.get(mount) or {}).get(ee)
        if flange is None:
            raise RuntimeError(f"{base}: no {ee} on {mount} (exported: {mounts}); re-run export_end_effectors.py")
        path = ee_file(root, fmt, flange)
        if not path.is_file():
            raise RuntimeError(f"end effector {ee} for {mount} not found: '{path}'")
        parts.append((str(path), mount, flange))
    key = '_'.join(f'{m}-{picked.get(m, "none")}' for m in sorted(choice))
    out = base.parent / 'composed' / key / (robot + {'usd': '.usda', 'mjcf': '.xml'}[fmt])
    out.parent.mkdir(parents=True, exist_ok=True)
    if fmt == 'mjcf':
        return compose_mjcf(str(base), [(p, f) for p, _, f in parts], str(out))
    return compose_usd(str(base), parts, str(out), namespace)


# ---------------------------------------------------------------- MuJoCo

def compose_mjcf(robot_xml, parts, out_xml):
    """parts: [(ee_xml, flange)]."""
    tree = parse_xml(robot_xml)
    root = tree.getroot()
    keys = {k.get('name'): _key_values(root, k) for k in root.iter('key')}
    ee_keys = []
    for ee_xml, flange in parts:
        body = root.find(f".//worldbody//body[@name='{flange['parent']}']")
        if body is None:
            raise RuntimeError(f'{robot_xml}: no body {flange["parent"]}')
        ee = parse_xml(ee_xml).getroot()
        tops = ee.find('worldbody').findall('body')
        if len(tops) != 1:
            raise RuntimeError(f'{ee_xml}: needs one top body, has {len(tops)}')
        top = tops[0]
        ee_keys.append(_ee_key(ee))
        for j in top.findall('freejoint') + [j for j in top.findall('joint') if j.get('type') == 'free']:
            top.remove(j)
        top.set('pos', ' '.join('%.9g' % v for v in flange['xyz']))
        top.set('quat', ' '.join('%.9g' % v for v in to_wxyz(quat_from_rpy(*flange['rpy']))))
        body.append(top)
        for tag in MJCF_SECTIONS:
            src = ee.find(tag)
            if src is not None and len(src):
                dst = root.find(tag)
                if dst is None:
                    dst = ET.SubElement(root, tag)
                dst.extend(list(src))
    _exclude_all(root)
    _rebuild_keys(root, keys, ee_keys)
    tree.write(out_xml)
    return out_xml


def _joints(root):
    """Joints in qpos order (document order) with their qpos sizes."""
    return [(j.get('name'), 7 if j.tag == 'freejoint' or j.get('type') == 'free' else 4 if j.get('type') == 'ball' else 1)
            for j in root.find('worldbody').iter() if j.tag in ('joint', 'freejoint')]


def _key_values(root, key):
    """({joint: qpos values}, ctrl values) of a key; only qpos and ctrl are kept through composition."""
    extra = set(key.attrib) - {'name', 'time', 'qpos', 'ctrl'}
    if extra:
        raise RuntimeError(f'keyframe {key.get("name")!r}: cannot compose {sorted(extra)}')
    qpos, out, i = key.get('qpos', '').split(), {}, 0
    joints = _joints(root)
    if qpos and len(qpos) != sum(n for _, n in joints):
        raise RuntimeError(f'keyframe {key.get("name")!r}: {len(qpos)} qpos for nq {sum(n for _, n in joints)}')
    for name, n in joints:
        out[name] = qpos[i:i + n] if qpos else None
        i += n
    return out, key.get('ctrl', '').split()


def _ee_key(ee):
    """The end effector's own keyframe ('home', else the first) without its free joint; zeros when it has none."""
    keys = {k.get('name'): k for k in ee.iter('key')}
    k = keys['home'] if 'home' in keys else next(iter(keys.values()), None)
    nu = len(ee.find('actuator')) if ee.find('actuator') is not None else 0
    if k is None:
        return {}, ['0'] * nu
    q, ctrl = _key_values(ee, k)
    return q, ctrl or ['0'] * nu


def _rebuild_keys(root, keys, ee_keys):
    """Robot keys in the composed qpos order: end-effector joints from their own key, their ctrl appended in
    actuator order (end-effector actuators follow the robot's)."""
    kf = root.find('keyframe')
    if kf is None:
        return
    joints = _joints(root)
    ee_q = {n: v for q, _ in ee_keys for n, v in q.items()}
    for k in kf.findall('key'):
        q, ctrl = keys[k.get('name')]
        if k.get('qpos'):
            k.set('qpos', ' '.join(v for name, n in joints for v in (q.get(name) or ee_q.get(name) or ['0'] * n)))
        if k.get('ctrl'):
            k.set('ctrl', ' '.join(ctrl + [v for _, c in ee_keys for v in c]))


def _exclude_all(root):
    bodies = [b.get('name') for b in root.find('worldbody').iter('body')]
    contact = root.find('contact')
    if contact is None:
        contact = ET.SubElement(root, 'contact')
    have = {frozenset((e.get('body1'), e.get('body2'))) for e in contact.findall('exclude')}
    for i, b1 in enumerate(bodies):
        for b2 in bodies[i + 1:]:
            if frozenset((b1, b2)) not in have:
                ET.SubElement(contact, 'exclude', body1=b1, body2=b2)


# ---------------------------------------------------------------- USD (text, no pxr)

def _pose_inverse(t, q):
    qi = qconj(q)
    return tuple(-v for v in rotate(qi, t)), qi


def _pose_mul(a, b):
    """a * b of (t, q) poses (b expressed in a)."""
    (ta, qa), (tb, qb) = a, b
    return tuple(x + y for x, y in zip(ta, rotate(qa, tb))), qmul(qa, qb)


def _pose_from_usd_matrix(m):
    """(t, q) of a USD row-major 4x4 (rotation rows, translation in the last row) without scale."""
    r = [[m[j][i] for j in range(3)] for i in range(3)]  # column-vector rotation
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s, 0.25 * s)
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2
        q = (0.25 * s, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s, (r[2][1] - r[1][2]) / s)
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2
        q = ((r[0][1] + r[1][0]) / s, 0.25 * s, (r[1][2] + r[2][1]) / s, (r[0][2] - r[2][0]) / s)
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2
        q = ((r[0][2] + r[2][0]) / s, (r[1][2] + r[2][1]) / s, 0.25 * s, (r[1][0] - r[0][1]) / s)
    return tuple(m[3][:3]), q


def _usd_matrix(t, q):
    cols = [rotate(q, e) for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]  # images of the axes = matrix rows in USD
    rows = [list(c) + [0.0] for c in cols] + [list(t) + [1.0]]
    return '( ' + ', '.join('(' + ', '.join('%.12g' % v for v in r) + ')' for r in rows) + ' )'


class _Spec:
    """A prim spec of the composed layer: specifier, metadata and properties, children by name."""

    def __init__(self, specifier='over', type_name=''):
        self.specifier, self.type_name, self.meta, self.props, self.children = specifier, type_name, [], [], {}

    def child(self, name, specifier='over', type_name=''):
        if name not in self.children:
            self.children[name] = _Spec(specifier, type_name)
        return self.children[name]

    def path(self, parts):
        spec = self
        for p in parts:
            spec = spec.child(p)
        return spec

    def render(self, name, indent=0):
        pad = '    ' * indent
        head = f'{pad}{self.specifier} {self.type_name + " " if self.type_name else ""}"{name}"'
        if self.meta:
            head += ' (\n' + ''.join(f'{pad}    {m}\n' for m in self.meta) + f'{pad})'
        lines = [head, pad + '{']
        lines += [pad + '    ' + p for p in self.props]
        for n, c in self.children.items():
            lines += c.render(n, indent + 1)
        return lines + [pad + '}']


def _parts(path):
    return [p for p in path.split('/') if p]


def compose_usd(robot_usd, parts, out_usda, namespace):
    """parts: [(ee_usd, mount, flange)]; writes out_usda and its controller YAML, returns out_usda."""
    out_dir = os.path.dirname(out_usda)
    rm = manifest(robot_usd)
    rname = _parts(rm['default_prim'])[0]
    top = _Spec('def', 'Xform')
    top.meta.append(f'prepend references = @{os.path.relpath(robot_usd, out_dir)}@')
    with open(os.path.join(os.path.dirname(robot_usd), rm['controller_yaml'])) as f:
        controllers = yaml.safe_load(f)
    for ee_usd, mount, flange in parts:
        em = manifest(ee_usd)
        parent = rm['links'].get(flange['parent'])
        if parent is None:
            raise RuntimeError(f'{robot_usd}: no link {flange["parent"]}')
        holder_path = _parts(parent)[1:] + [mount]
        holder = top.path(holder_path[:-1]).child(mount, 'def', 'Xform')
        holder.meta.append(f'prepend references = @{os.path.relpath(ee_usd, out_dir)}@<{em["default_prim"]}>')
        fl = (tuple(flange['xyz']), quat_from_rpy(*flange['rpy']))
        if em['articulation_root'] is None:  # a sensor: Xforms only, carried by the parent link's body
            rif = flange['root_in_file']
            root_in_file = (tuple(rif['xyz']), quat_from_rpy(*rif['rpy']))
        else:
            root_in_file = _pose_from_usd_matrix(em['articulation_root_in_file'])
        holder.props += [f'matrix4d xformOp:transform = {_usd_matrix(*_pose_mul(fl, _pose_inverse(*root_in_file)))}',
                         'uniform token[] xformOpOrder = ["xformOp:transform"]']
        ee_root = _parts(em['default_prim'])[0]
        rel = lambda p: _parts(p)[1:] if _parts(p)[0] == ee_root else _parts(p)  # noqa: E731
        for n in em['namespaced_nodes']:
            holder.path(rel(n)).props.append(f'custom string inputs:nodeNamespace = "{namespace}"')
        if em['articulation_root'] is None:
            continue
        art = holder.path(rel(em['articulation_root']))
        art.meta.append('delete apiSchemas = [' + ', '.join(f'"{s}"' for s in ROOT_SCHEMAS) + ']')
        for g in em['control_graphs']:
            holder.path(rel(g)).meta.append('active = false')
        body1 = '/' + '/'.join([rname] + holder_path + rel(em['articulation_root']))
        joint = top.child('Physics').child(flange.get('joint') or f'{mount}_mount_joint', 'def', 'PhysicsFixedJoint')
        q = to_wxyz(fl[1])
        joint.props += [f'rel physics:body0 = <{parent}>', f'rel physics:body1 = <{body1}>',
                        'point3f physics:localPos0 = (%.12g, %.12g, %.12g)' % fl[0],
                        'quatf physics:localRot0 = (%.12g, %.12g, %.12g, %.12g)' % q,
                        'point3f physics:localPos1 = (0, 0, 0)', 'quatf physics:localRot1 = (1, 0, 0, 0)']
        ee_yaml = os.path.join(os.path.dirname(ee_usd), em['controller_yaml'])
        if os.path.isfile(ee_yaml):  # sensors have no controllers
            with open(ee_yaml) as f:
                _merge_controllers(controllers, yaml.safe_load(f))
    yaml_name = rname + '_ros2_control.yaml'
    for node in rm['controller_config_nodes']:
        top.path(_parts(node)[1:]).props.append(f'custom string inputs:controllerConfig = "{yaml_name}"')
    text = ['#usda 1.0', '(', f'    defaultPrim = "{rname}"', '    metersPerUnit = 1', '    upAxis = "Z"', ')', '']
    text += top.render(rname)
    with open(out_usda, 'w') as f:
        f.write('\n'.join(text) + '\n')
    with open(os.path.join(out_dir, yaml_name), 'w') as f:
        f.write(f'# Composed by sobits_sim_worlds end_effectors.py from {os.path.basename(robot_usd)} and its end effectors\n')
        yaml.safe_dump(controllers, f, sort_keys=False)
    return out_usda


def _merge_controllers(robot, ee):
    """The end effector's controllers (every one with joints) into the robot's controller_manager config."""
    cm = robot['/**/controller_manager']['ros__parameters']
    ee_cm = ee['/**/controller_manager']['ros__parameters']
    for key, val in ee.items():
        name = key.split('/')[-1]
        params = (val or {}).get('ros__parameters') or {} if isinstance(val, dict) else {}
        if key.startswith('/**/') and name != 'controller_manager' and params.get('joints') and name in ee_cm:
            if key in robot:
                raise RuntimeError(f'controller {name} is defined by the robot and an end effector')
            robot[key] = val
            cm[name] = ee_cm[name]
