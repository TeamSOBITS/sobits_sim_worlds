"""Write a MuJoCo scene = exported world + exported robot at a pose, for mujoco_ros2_control (`mujoco_model`).

  python3 scripts/mujoco_scene.py --world export/mjcf/rcw2026_arena/rcw2026_arena.xml \\
      --robot export/mjcf/robots/sobit_home/sobit_home.xml --pose -6 1.5 0 0 [--out PATH] \\
      [--object demo_trash_box=trash_box ...]

The robot's sections come first (its joints lead qpos, so its `home` keyframe is kept with the root pose set to
--pose and the world's joints appended at their defaults), the world's mesh paths stay relative to its own
directory, and its degree-valued joint ranges are converted because the robot is authored in radians.
--object ENTITY=MODEL adds a pool object (ADR 0002): the exported single-model MJCF <models dir>/MODEL/MODEL.xml as a
free body named ENTITY (its joint ENTITY_joint, its other names prefixed "ENTITY/"), parked off the arena (park slot
n, in the scene file and so in the keyframe), and listed in <custom><text name="sobits_pool"> with the model's
link offset, so mujoco.sim_server can spawn (teleport in) and delete (park) it.
Only the standard library is needed. Prints the scene path.
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

from sobits_sim_worlds.importers import primitive, simready, toxsam
from sobits_sim_worlds.sim_control.profiles import park_pose

ROBOT_FIRST = ("option", "visual", "equality", "actuator")  # one source: the robot (keyframe: build())
MERGED = ("extension", "asset", "contact", "sensor", "tendon", "custom")  # extension: mujoco.plugin.lidar instances
# <custom><text name=POOL_TEXT data=...>: "entity model ox oy oz qw qx qy qz" per pool object, ";"-separated
POOL_TEXT = "sobits_pool"


def _parse(path):
    return ET.parse(path).getroot()


def _joint_qpos0(body, joint):
    """Default qpos of one world joint: a free joint takes its body's pose, everything else sits at 0."""
    if joint.tag == "freejoint" or joint.get("type") == "free":
        pos = body.get("pos", "0 0 0").split()
        quat = body.get("quat", "1 0 0 0").split()
        return pos + quat
    return ["0"] * (4 if joint.get("type") == "ball" else 1)


def world_qpos0(worldbody):
    """qpos of the world's joints in MuJoCo's order (document order of the body tree)."""
    out = []
    for body in worldbody.iter("body"):
        for child in body:
            if child.tag in ("joint", "freejoint"):
                out += _joint_qpos0(body, child)
    return out


def deg_ranges_to_rad(root):
    """World files from gz export carry degree ranges; the scene compiles with angle="radian".

    MuJoCo reads only hinge/ball joint ranges as angles (type defaults to hinge); slide joints and tendons are metres.
    """
    comp = root.find("compiler")
    if comp is not None and comp.get("angle", "degree") == "radian":
        return
    for e in root.iter():
        if e.tag == "joint" and e.get("range") and e.get("type", "hinge") in ("hinge", "ball"):
            e.set("range", " ".join(f"{math.radians(float(v)):.9g}" for v in e.get("range").split()))
        if e.get("euler"):
            raise SystemExit("error: euler attributes in the world need a conversion this script lacks")


def merge_defaults(robot, world):
    """One <default> tree: the robot's root default plus the world's named classes (sdf2mjcf emits only those)."""
    rdef, wdef = robot.find("default"), world.find("default")
    if wdef is None or rdef is None:
        return rdef if rdef is not None else wdef
    if any(c.tag != "default" for c in wdef):
        raise SystemExit("error: both robot and world set root <default> values; merge them by hand")
    taken = {d.get("class") for d in rdef.iter("default")}
    for cls in wdef:
        clash = taken & {d.get("class") for d in cls.iter("default")}
        if clash:
            raise SystemExit(f"error: default class(es) {sorted(clash)} defined by both robot and world")
        rdef.append(cls)
    return rdef


def absolutize_robot_files(robot, robot_path):
    """Asset files of a robot (or pool model) relative to its own meshdir/texturedir made absolute: absolute paths
    ignore the scene's (world) dirs."""
    rdir = os.path.dirname(os.path.abspath(robot_path))
    comp = robot.find("compiler")
    get = (lambda k: comp.get(k)) if comp is not None else (lambda k: None)
    asset = get("assetdir") or ""
    dirs = {"mesh": get("meshdir") or asset, "hfield": get("meshdir") or asset,
            "skin": get("meshdir") or asset, "texture": get("texturedir") or asset}
    for e in robot.iter():
        f = e.get("file")
        if f and not os.path.isabs(f):
            e.set("file", os.path.normpath(os.path.join(rdir, dirs.get(e.tag, ""), f)))


def is_free(body):
    return body.find("freejoint") is not None or any(j.get("type") == "free" for j in body.findall("joint"))


def _prefix(e, attrs, prefix):
    for a in attrs:
        if e.get(a):
            e.set(a, prefix + e.get(a))


def pool_object(model_path, entity, slot):
    """(body, assets, default classes, pool line) of one exported single-model MJCF: its free link renamed to
    entity and parked in park slot `slot`; assets and classes it uses, names prefixed "entity/"."""
    model = _parse(model_path)
    absolutize_robot_files(model, model_path)
    link = next((b for b in model.find("worldbody") if b.tag == "body" and is_free(b)), None)
    if link is None:
        raise SystemExit(f"error: {model_path} has no free body to pool")
    used = {e.get(a) for e in link.iter() for a in ("material", "mesh") if e.get(a)}
    masset = model.find("asset")
    assets = [a for a in (masset if masset is not None else []) if a.tag != "texture" and a.get("name") in used]
    textures = {a.get("texture") for a in assets}
    assets = [a for a in (masset if masset is not None else []) if a.tag == "texture" and a.get("name") in textures] \
        + assets
    p = entity + "/"
    for e in link.iter():
        if e.tag == "freejoint" or (e.tag == "joint" and e.get("type") == "free"):
            e.set("name", f"{entity}_joint")
        elif e is not link:
            _prefix(e, ("name",), p)
        _prefix(e, ("material", "mesh", "class", "childclass", "hfield"), p)
    for a in assets:
        _prefix(a, ("name", "texture", "class"), p)
    classes = []
    mdef = model.find("default")
    for cls in (mdef if mdef is not None else []):
        if cls.tag == "default":
            for d in cls.iter("default"):
                _prefix(d, ("class",), p)
            classes.append(cls)
    offset = link.get("pos", "0 0 0").split() + link.get("quat", "1 0 0 0").split()
    park = park_pose(slot)
    link.set("name", entity)
    link.set("pos", " ".join(f"{park[i] + float(offset[i]):.9g}" for i in range(3)))
    link.set("quat", " ".join(offset[3:]))
    model_name = os.path.splitext(os.path.basename(model_path))[0]
    return link, assets, classes, " ".join([entity, model_name] + offset)


def _section(scene, tag, before=("worldbody",)):
    """The scene's <tag>, created in front of the first of `before` present when missing."""
    dst = scene.find(tag)
    if dst is None:
        anchor = next(scene.find(t) for t in before if scene.find(t) is not None)
        dst = ET.Element(tag)
        scene.insert(list(scene).index(anchor), dst)
    return dst


def pool_models_dir(world_path):
    """<asset root>/mjcf/models next to <asset root>/mjcf/<world>/<world>.xml."""
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(world_path))), "models")


def model_file(model, models_dir):
    """MJCF of a pool model: <models_dir>/<m>/<m>.xml, or a simready://<asset> (ADR 0004) or toxsam://<name>
    (ADR 0005) uri, fetched and converted on first use into the asset root that holds models_dir."""
    for importer, match in ((simready, simready.is_simready), (toxsam, toxsam.is_toxsam),
                            (primitive, primitive.is_primitive)):
        if match(model):
            return str(importer.ensure(model, "mujoco", os.path.dirname(os.path.dirname(os.path.abspath(models_dir)))))
    return os.path.join(models_dir, model, model + ".xml")


def add_pool(scene, objects, models_dir):
    """Append the pool objects {entity: model} to the scene (bodies at the end of the worldbody, after the world's,
    so their joints come last in qpos); returns the pool bodies."""
    taken = {b.get("name") for b in scene.iter("body")}
    bodies, lines = [], []
    for slot, (entity, model) in enumerate(objects.items()):
        if entity in taken:
            raise SystemExit(f"error: pool entity {entity!r} is already a body of the scene")
        body, assets, classes, line = pool_object(model_file(model, models_dir), entity, slot)
        if classes:
            _section(scene, "default", ("asset", "worldbody")).extend(classes)
        if assets:
            _section(scene, "asset").extend(assets)
        bodies.append(body)
        lines.append(line)
    scene.find("worldbody").extend(bodies)
    ET.SubElement(_section(scene, "custom"), "text", name=POOL_TEXT, data=";".join(lines))
    return bodies


def build(world_path, robot_path, pose, name, keyframe, objects=None, models_dir=None):
    """The scene element; objects {entity: model} are pooled from models_dir (default: pool_models_dir)."""
    world, robot = _parse(world_path), _parse(robot_path)
    deg_ranges_to_rad(world)
    absolutize_robot_files(robot, robot_path)
    scene = ET.Element("mujoco", model=f"scene_{name}")
    wdir = os.path.dirname(os.path.abspath(world_path))
    wcomp = world.find("compiler")
    comp = ET.SubElement(scene, "compiler", angle="radian")
    for key in ("meshdir", "texturedir"):
        val = wcomp.get(key, ".") if wcomp is not None else "."
        comp.set(key, os.path.normpath(os.path.join(wdir, val)))
    for tag in ROBOT_FIRST:
        src = robot.find(tag)
        if src is not None:
            scene.append(src)
    # Clip planes scale with the model extent (24 m for an arena: near 0.24 m hid the hand cameras'
    # fingers and held objects). A fixed extent gives near 0.01 m and far 100 m in every world.
    vis = scene.find("visual")
    if vis is None:
        vis = ET.SubElement(scene, "visual")
    vmap = vis.find("map")
    if vmap is None:
        vmap = ET.SubElement(vis, "map")
    vmap.set("znear", "0.005")
    vmap.set("zfar", "50")
    ET.SubElement(scene, "statistic", extent="2")
    default = merge_defaults(robot, world)
    if default is not None:
        scene.append(default)
    for tag in MERGED:
        dst = None
        for src in (robot.find(tag), world.find(tag)):
            if src is None:
                continue
            if dst is None:
                dst = ET.SubElement(scene, tag)
            dst.extend(list(src))
    wb = ET.SubElement(scene, "worldbody")
    rwb = robot.find("worldbody")
    root_body = next(b for b in rwb if b.tag == "body")
    x, y, z, yaw = pose
    base_z = float(root_body.get("pos", "0 0 0").split()[2])
    root_pose = [f"{x:.9g}", f"{y:.9g}", f"{z + base_z:.9g}",
                 f"{math.cos(yaw / 2):.9g}", "0", "0", f"{math.sin(yaw / 2):.9g}"]
    root_body.set("pos", " ".join(root_pose[:3]))
    root_body.set("quat", " ".join(root_pose[3:]))
    wb.extend(list(rwb))
    wb.extend(list(world.find("worldbody")))
    pool = add_pool(scene, objects, models_dir or pool_models_dir(world_path)) if objects else []
    key = robot.find(f"keyframe/key[@name='{keyframe}']")
    if key is not None:
        qpos = key.get("qpos", "").split() or world_qpos0(rwb)  # ctrl-only key: the robot's default qpos
        if root_body.find("freejoint") is not None or any(j.get("type") == "free" for j in root_body.findall("joint")):
            qpos[:7] = root_pose
        qpos += world_qpos0(world.find("worldbody"))
        pool_wb = ET.Element("worldbody")
        pool_wb.extend(pool)
        qpos += world_qpos0(pool_wb)
        kf = ET.SubElement(scene, "keyframe")
        k = ET.SubElement(kf, "key", name=keyframe, qpos=" ".join(qpos))
        if key.get("ctrl"):
            k.set("ctrl", key.get("ctrl"))
    return scene


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--world", required=True)
    ap.add_argument("--robot", required=True)
    ap.add_argument("--pose", type=float, nargs=4, default=[0.0, 0.0, 0.0, 0.0], metavar=("X", "Y", "Z", "YAW"))
    ap.add_argument("--name", help="robot entity name (default: robot file stem)")
    ap.add_argument("--keyframe", default="home", help="robot keyframe to carry over (default home)")
    ap.add_argument("--out", help="default: <world dir>/scene_<name>.xml")
    ap.add_argument("--object", action="append", default=[], metavar="ENTITY=MODEL",
                    help="pool object (repeatable); MODEL from --models-dir")
    ap.add_argument("--models-dir", help="single-model MJCFs (default: <world dir>/../models)")
    a = ap.parse_args()
    print(write(a.world, a.robot, a.pose, a.name, a.keyframe, a.out, parse_objects(a.object), a.models_dir))
    return 0


def parse_objects(specs):
    """["e=m", "e2=m2 e3=m3"] (space or comma separated too) -> {entity: model}; a bare "m" is entity m, a bare
    simready://<asset> is entity <asset>, a bare toxsam://<name> entity <name>."""
    out = {}
    for spec in specs:
        for item in spec.replace(",", " ").split():
            if simready.is_simready(item):
                out[simready.parse_uri(item)[0]] = item
                continue
            if toxsam.is_toxsam(item):
                out[toxsam.parse_uri(item)] = item
                continue
            if primitive.is_primitive(item):
                out[primitive.parse_uri(item)] = item
                continue
            entity, _, model = item.partition("=")
            out[entity] = model or entity
    return out


def write(world_path, robot_path, pose, name=None, keyframe="home", out=None, objects=None, models_dir=None):
    """Build the scene and write it to out (default <world dir>/scene_<name>.xml); returns its path."""
    name = name or os.path.splitext(os.path.basename(robot_path))[0]
    out = out or os.path.join(os.path.dirname(os.path.abspath(world_path)), f"scene_{name}.xml")
    scene = build(world_path, robot_path, [float(v) for v in pose], name, keyframe, objects, models_dir)
    ET.indent(scene)
    ET.ElementTree(scene).write(out, xml_declaration=False, encoding="unicode")
    with open(out, "a") as f:
        f.write("\n")
    return out


if __name__ == "__main__":
    sys.exit(main())
