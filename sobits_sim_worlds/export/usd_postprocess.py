"""Author Isaac Sim (PhysX) settings the SDF converter cannot express.

- physxArticulation:sleepThreshold = 0 on every articulation root. PhysX 110.3 (Isaac Sim 6.1) spins a GPU
  articulation kernel forever when an articulation falls asleep while a tensor-API view is active
  (ros2_control, IMU, Isaac Lab); see urdf2usd_ros/docs/isaac_gpu_articulation_sleep_stall.md.
- the floor is at z = 0: gz-usd writes an SDF plane as a 0.25 m slab centred on it and lowers the model by half of
  that only when the model has both a plane visual and a plane collision (IsPlane), so the visual-only tiles and
  the collision-only ground_plane of world_common.xacro came out 0.125 m too high; they are lowered here.
- floor_plane* tiles and ground_plane are visual only; one infinite collision plane at their top carries the
  robots. A 100 m box (empty world) lifts cylinder wheels 2 cm off its surface; Isaac Lab trains on a plane.
- the floor plane's friction is the SDF floor's (world_common.xacro floor_mu) with combine mode min: a floor contact
  gets the lower of the two frictions, as in Gazebo and MuJoCo (export.mjcf_postprocess).
- a sky DomeLight on worlds (stages with a DistantLight sun): without one the background renders black and
  shadowed sides go dark. Its colour makes Isaac Sim show the world's sky colour (the SDF's <scene><background>,
  export.sky.isaac_dome) as Gazebo and MuJoCo show it; --sky R G B on the command line, else the SDF next to the export (sdf/ for usd/).
- physxScene:timeStepsPerSecond on the physics scene from the SDF's physics step (export.step), as Gazebo and MuJoCo
  step; without it PhysX runs 60 steps/s.
Idempotent; run with a pxr python (IsaacLab venv) after export_sim_formats.py:
  python3 scripts/postprocess_usd.py export/usd
"""
import argparse
import sys
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

SLEEP_ATTR = 'physxArticulation:sleepThreshold'
FLOOR_PREFIXES = ('floor_plane', 'ground_plane')
FLOOR_COLLIDER = 'floor_collision'
SKY = 'sky'
SKY_COLOR = (0.3, 0.55, 0.85)  # world_common.xacro's default sky, when the world's SDF is not at hand; untextured
SKY_INTENSITY = 600.0
RATE_ATTR = 'physxScene:timeStepsPerSecond'
FLOOR_MATERIAL = 'floor_physics'
FLOOR_MU = 1.0  # world_common.xacro's floor_mu, when the world's SDF is not at hand


def find_usd(paths):
    out = []
    for p in map(Path, paths):
        out += sorted(p.rglob('*.usd[ac]')) + sorted(p.rglob('*.usd')) if p.is_dir() else [p]
    return sorted(set(out))


def disable_articulation_sleep(stage):
    """Apply PhysxArticulationAPI + sleepThreshold 0 on articulation roots; return changed prim paths."""
    changed = []
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            continue
        attr = prim.GetAttribute(SLEEP_ATTR)
        lo = prim.GetMetadata('apiSchemas')  # unregistered tokens are dropped by GetAppliedSchemas()
        if attr and attr.Get() == 0.0 and lo and 'PhysxArticulationAPI' in lo.GetAddedOrExplicitItems():
            continue
        # The schema is not registered outside Kit, so author the token and the attribute by name.
        prim.AddAppliedSchema('PhysxArticulationAPI')
        prim.CreateAttribute(SLEEP_ATTR, Sdf.ValueTypeNames.Float).Set(0.0)
        changed.append(prim.GetPath().pathString)
    return changed


def level_floor(stage, z=0.0):
    """Lower (or raise) the floor prims so that their top is at z; return the paths moved."""
    root = stage.GetDefaultPrim()
    if not root:
        return []
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
    moved = []
    for prim in root.GetChildren():
        if not prim.GetName().startswith(FLOOR_PREFIXES) or not prim.IsA(UsdGeom.Xform):
            continue
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty() or abs(box.GetMax()[2] - z) < 1e-6:
            continue
        op = prim.GetAttribute('xformOp:translate')
        if not op or op.Get() is None:
            continue
        t = op.Get()
        op.Set(type(t)(t[0], t[1], t[2] - (box.GetMax()[2] - z)))
        moved.append(prim.GetPath().pathString)
    plane = stage.GetPrimAtPath(root.GetPath().AppendChild(FLOOR_COLLIDER))  # ours, from an earlier run
    op = plane.GetAttribute('xformOp:translate') if plane else None
    if op and op.Get() is not None and abs(op.Get()[2] - z) > 1e-6:
        op.Set(type(op.Get())(op.Get()[0], op.Get()[1], z))
        moved.append(plane.GetPath().pathString)
    return moved


def visual_only_floor(stage):
    """Disable the floor prims' collisions and add one collision plane at their top; return changed paths."""
    root = stage.GetDefaultPrim()
    if not root:
        return []
    tiles = [p for p in root.GetChildren() if p.GetName().startswith(FLOOR_PREFIXES)]
    colliders = [p for t in tiles for p in Usd.PrimRange(t) if p.HasAPI(UsdPhysics.CollisionAPI)]
    plane_path = root.GetPath().AppendChild(FLOOR_COLLIDER)
    if not colliders or stage.GetPrimAtPath(plane_path):
        return []
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
    top = max(cache.ComputeWorldBound(p).ComputeAlignedRange().GetMax()[2] for p in colliders)
    binding = UsdShade.MaterialBindingAPI(colliders[0])
    # gz-usd binds the physics material without a purpose
    material = binding.GetDirectBinding('physics').GetMaterial() or binding.GetDirectBinding().GetMaterial()
    for p in colliders:
        UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(False)
    plane = UsdGeom.Plane.Define(stage, plane_path)
    plane.CreateAxisAttr(UsdGeom.Tokens.z)
    plane.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdGeom.XformCommonAPI(plane).SetTranslate((0.0, 0.0, top))
    UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
    if material:
        UsdShade.MaterialBindingAPI.Apply(plane.GetPrim()).Bind(
            material, UsdShade.Tokens.weakerThanDescendants, 'physics')
    return [p.GetPath().pathString for p in colliders] + [plane_path.pathString]


def floor_mu_of(sdf):
    """mu of the SDF's ground_plane collision (world_common.xacro), None without one."""
    import xml.etree.ElementTree as ET
    for model in ET.parse(sdf).getroot().iter('model'):
        if model.get('name') == 'ground_plane':
            mu = model.findtext('link/collision/surface/friction/ode/mu')
            return float(mu) if mu is not None else None
    return None


def floor_friction(stage, mu):
    """The floor plane's own physics material (friction mu, combine min); return its path when something changed."""
    root = stage.GetDefaultPrim()
    plane = stage.GetPrimAtPath(root.GetPath().AppendChild(FLOOR_COLLIDER)) if root else None
    if not plane:
        return None
    path = root.GetPath().AppendChild('Looks').AppendChild(FLOOR_MATERIAL)
    want = {'physics:staticFriction': mu, 'physics:dynamicFriction': mu, 'physics:restitution': 0.0,
            'physxMaterial:frictionCombineMode': 'min'}
    prim = stage.GetPrimAtPath(path)
    bound = UsdShade.MaterialBindingAPI(plane).GetDirectBinding('physics').GetMaterialPath()
    if prim and bound == path and all(prim.GetAttribute(k).Get() == v for k, v in want.items()):
        return None
    prim = UsdShade.Material.Define(stage, path).GetPrim()
    UsdPhysics.MaterialAPI.Apply(prim)
    for k, v in want.items():
        kind = Sdf.ValueTypeNames.Token if isinstance(v, str) else Sdf.ValueTypeNames.Float
        prim.CreateAttribute(k, kind).Set(v)
    binding = UsdShade.MaterialBindingAPI.Apply(plane)
    binding.Bind(UsdShade.Material(prim), UsdShade.Tokens.weakerThanDescendants, 'physics')
    return path.pathString


def physics_rate(stage, step):
    """physxScene:timeStepsPerSecond = 1 / step on every physics scene; return the rate when something changed."""
    if not step:
        return None
    rate, changed = int(round(1.0 / step)), False
    for p in stage.Traverse():
        if p.IsA(UsdPhysics.Scene) and p.GetAttribute(RATE_ATTR).Get() != rate:
            p.CreateAttribute(RATE_ATTR, Sdf.ValueTypeNames.UInt).Set(rate)
            changed = True
    return rate if changed else None


def sibling_sdf(usd_path):
    """<root>/sdf/.../<name>.sdf of <root>/usd/.../<name>.usda (the export's layout), or None."""
    parts = list(Path(usd_path).resolve().parts)
    if 'usd' not in parts:
        return None
    parts[len(parts) - 1 - parts[::-1].index('usd')] = 'sdf'
    sdf = Path(*parts).with_suffix('.sdf')
    return sdf if sdf.is_file() else None


def add_sky(stage, color=None):
    """<defaultPrim>/sky DomeLight of colour `color` on a world with a sun: defined when there is no dome, its
    colour updated when it is ours; return its path when something changed, else None."""
    from sobits_sim_worlds.export.sky import isaac_dome
    color = Gf.Vec3f(*isaac_dome(color or SKY_COLOR))  # what the dome needs to show that sky colour
    root = stage.GetDefaultPrim()
    lights = [p for p in stage.Traverse() if p.IsA(UsdLux.DistantLight) or p.IsA(UsdLux.DomeLight)]
    if not root or not any(p.IsA(UsdLux.DistantLight) for p in lights):
        return None
    path = root.GetPath().AppendChild(SKY)
    domes = [p for p in lights if p.IsA(UsdLux.DomeLight)]
    if domes:
        mine = [p for p in domes if p.GetPath() == path]
        if not mine or Gf.IsClose(UsdLux.DomeLight(mine[0]).GetColorAttr().Get(), color, 1e-6):
            return None
        UsdLux.DomeLight(mine[0]).GetColorAttr().Set(color)
        return path.pathString
    dome = UsdLux.DomeLight.Define(stage, path)
    dome.CreateColorAttr(color)
    dome.CreateIntensityAttr(SKY_INTENSITY)
    return dome.GetPath().pathString


def process(path, dry_run=False, sky=None):
    """sky: the world's sky colour (r, g, b); None reads the SDF next to the export."""
    sdf = sibling_sdf(path)
    if sky is None:
        from sobits_sim_worlds.export.sky import background_of
        sky = background_of(sdf) if sdf else None
    mu = (floor_mu_of(sdf) if sdf else None) or FLOOR_MU
    stage = Usd.Stage.Open(str(path))
    if not stage:
        print('error: cannot open %s' % path, file=sys.stderr)
        return None
    changed = disable_articulation_sleep(stage)
    level = level_floor(stage)
    floor = visual_only_floor(stage)
    friction = floor_friction(stage, mu)
    sky = add_sky(stage, sky)
    from sobits_sim_worlds.export.step import step_of
    rate = physics_rate(stage, step_of(sdf) if sdf else None)
    if (changed or level or floor or friction or sky or rate) and not dry_run:
        stage.GetRootLayer().Save()
    return changed, floor, sky, friction, rate


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('paths', nargs='+', help='usd files or directories')
    ap.add_argument('--dry-run', action='store_true', help='report only, do not save')
    ap.add_argument('--sky', nargs=3, type=float, metavar=('R', 'G', 'B'),
                    help="sky colour of the worlds (default: the <scene><background> of the SDF next to each export)")
    a = ap.parse_args(argv)
    failed = 0
    for f in find_usd(a.paths):
        result = process(f, a.dry_run, tuple(a.sky) if a.sky else None)
        if result is None:
            failed += 1
            continue
        changed, floor, sky, friction, rate = result
        if changed:
            print('%s: sleep disabled on %d articulation(s)' % (f, len(changed)))
        if floor:
            print('%s: floor visual only, %d tile collider(s) off, plane %s' % (f, len(floor) - 1, floor[-1]))
        if sky:
            print('%s: sky dome %s' % (f, sky))
        if friction:
            print('%s: floor friction %s' % (f, friction))
        if rate:
            print('%s: %d physics steps/s' % (f, rate))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
