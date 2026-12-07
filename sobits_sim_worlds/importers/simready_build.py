"""Build the simulator files of one SimReady package (ADR 0004). Needs pxr (usd-core), numpy and scipy; mujoco for
the MuJoCo check, huggingface_hub for fetch(); the converters gz-usd usd2sdf ($USD2SDF_BIN) and gz-mujoco sdf2mjcf
($SDF2MJCF_BIN). Run through scripts/import_simready.py.

Mass distribution: the package's centre of mass and inertia are checked against its collider (simready_inertia);
a pinned value in config/simready_assets.yaml, or the collider's when the check fails, goes to all three simulators
(the Isaac wrapper authors it on the rigid body, model.sdf gets it as the link inertial, the MJCF follows the SDF).

Frames: the entity frame of every simulator is the package's rigid body prim (/RootNode/Geometry/<obj>), so Isaac
(which moves that prim), MuJoCo and Gazebo agree on poses. The Isaac wrapper shifts the referenced root by the
inverse of the body transform; the Gazebo model drops usd2sdf's link pose (the body in the root), and the MuJoCo
model is converted from that SDF.
"""
import datetime
import json
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from sobits_sim_worlds.importers import simready
from sobits_sim_worlds.assets import mass_properties
from sobits_sim_worlds.importers import simready_inertia as inertia

# CoACD threshold of sdf2mjcf's convex decomposition of the MuJoCo colliders.
COACD_THRESHOLD = 0.05
CHANGES = ('Isaac: referenced unchanged (PhysX variant enabled, shifted to the rigid body frame); Gazebo: '
           'converted with gz-usd usd2sdf (mass, inertia, friction and convex-decomposition colliders from the '
           'package), model frame moved to the rigid body; MuJoCo: converted from that SDF with gz-mujoco sdf2mjcf '
           '(CoACD colliders)')
INERTIA_NOTE = {
    'pinned': 'mass distribution (centre of mass, inertia) from config/simready_assets.yaml in all simulators',
    'computed': 'mass distribution (centre of mass, inertia) computed from the collider at the package mass in all '
                'simulators: the package\'s fails the check (%s)',
}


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


# ------------------------------------------------------------------------------------------------- simulator files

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


def write_isaac(out, asset, root_usd, body_rel, body_path, revision, mass_props=None):
    """Wrapper stage: /<asset>/asset references the package root with the PhysX variant enabled, shifted by the
    inverse body transform so the rigid body frame sits at the model origin. mass_props (inertia.MassProperties in
    the body frame) is authored on the rigid body, where it overrides its colliders' MassAPI values."""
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
    if mass_props is not None:  # authored on the saved wrapper, where the reference (and the body) resolve
        stage = Usd.Stage.Open(str(path))
        api = UsdPhysics.MassAPI.Apply(stage.GetPrimAtPath('/%s/%s' % (asset, rel_body)))
        moments, quat = mass_props.principal()
        api.CreateMassAttr(float(mass_props.mass))
        api.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in mass_props.com]))
        api.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(v) for v in moments]))
        api.CreatePrincipalAxesAttr(Gf.Quatf(float(quat[0]), Gf.Vec3f(*[float(v) for v in quat[1:]])))
        stage.GetRootLayer().Save()
    return path, rel_body


# ------------------------------------------------------------------------------------- usd2sdf / sdf2mjcf

CONVERTED = 'gz'  # usd2sdf output (meshes, textures) under the asset dir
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


def set_inertial(link, props):
    """Replace a link's <inertial> by props (body frame = link frame)."""
    old = link.find('inertial')
    index = list(link).index(old) if old is not None else 0
    if old is not None:
        link.remove(old)
    el = ET.Element('inertial')
    ET.SubElement(el, 'pose').text = '%s 0 0 0' % ' '.join('%.6g' % v for v in props.com)
    ET.SubElement(el, 'mass').text = '%.6g' % props.mass
    tensor = ET.SubElement(el, 'inertia')
    i = props.inertia
    for tag, v in (('ixx', i[0, 0]), ('ixy', i[0, 1]), ('ixz', i[0, 2]), ('iyy', i[1, 1]), ('iyz', i[1, 2]),
                   ('izz', i[2, 2])):
        ET.SubElement(tensor, tag).text = '%.6g' % v
    link.insert(index, el)


def convert_sdf(out, asset, stage, meta, mass_props=None, changes=CHANGES):
    """Gazebo model.sdf from the package with usd2sdf ($USD2SDF_BIN; $USD_PATH/lib is put on LD_LIBRARY_PATH).

    The stage (PhysX variant enabled) is flattened and converted under out/gz; the model is renamed to the asset,
    its single link moved to the model frame (the model frame becomes the rigid body frame, ADR 0004) and its
    file references made relative to out; mass_props (body frame) replaces usd2sdf's inertial. Returns (path, link
    pose in the root the link had)."""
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
    if mass_props is not None:
        set_inertial(links[0], mass_props)
    for tag in _MAP_TAGS:
        for e in model.iter(tag):
            if e.text and not os.path.isabs(e.text) and '://' not in e.text:
                e.text = '%s/%s' % (CONVERTED, e.text.strip())
    sdf = ET.Element('sdf', version='1.11')
    sdf.append(model)
    ET.indent(sdf)
    path = out / 'model.sdf'
    ET.ElementTree(sdf).write(path, encoding='unicode', xml_declaration=True)
    write_model_config(out, asset, meta, changes)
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

def pinned_inertia(asset, revision):
    """The mass distribution config/simready_assets.yaml pins for asset at revision ({'com', 'inertia'[, 'mass']}),
    or None."""
    import yaml
    from sobits_sim_worlds.assets.layout import PKG
    path = PKG / 'config' / 'simready_assets.yaml'
    entry = ((yaml.safe_load(path.read_text()) if path.exists() else None) or {}).get(asset) or {}
    return entry.get('inertia') if entry.get('revision') == revision else None


def mass_distribution(asset, revision, body):
    """(MassProperties for the simulators or None to keep the package's, record for simready.json).

    A pinned value from config/simready_assets.yaml wins; else the package's is kept unless inertia.check() finds
    it impossible or off from its collider, then the collider's (at the package mass) is used."""
    comp = inertia.computed(body)
    pkg = inertia.package(body, comp)
    problems = mass_properties.check(pkg, comp, inertia.collider_points(body))
    record = {'package': pkg and pkg.as_dict(), 'collider': comp and comp.as_dict(),
              'collider_from': comp and comp.method, 'problems': problems}
    pinned = pinned_inertia(asset, revision)
    if pinned:
        mass = pinned.get('mass', pkg.mass if pkg else comp.mass)
        used, record['used'] = mass_properties.MassProperties.from_dict(dict(pinned, mass=mass)), 'pinned'
    elif problems and comp is not None:
        used, record['used'] = comp, 'computed'
    else:
        used, record['used'] = None, 'package'
    return used, record


def build(asset, revision=simready.REVISION, root=None, formats=simready.SIMS, log=print):
    """Fetch one asset and build its files for formats; records simready.json and returns its data."""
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
    mass_props, data['inertia'] = mass_distribution(asset, revision, body)
    if mass_props is not None:
        note = INERTIA_NOTE[data['inertia']['used']]
        data['changes'] = '%s; %s' % (CHANGES, note % '; '.join(data['inertia']['problems']) if '%s' in note else note)
        log('%s: inertia %s (%s)' % (asset, data['inertia']['used'], '; '.join(data['inertia']['problems']) or '-'))
    if 'isaac' in formats:
        _, rel_body = write_isaac(out, asset, root_usd, body_rel, body.GetPath(), revision, mass_props)
        data['rigid_body'] = rel_body
        status['isaac'] = 'ok'
    else:
        data['rigid_body'] = 'asset/' + '/'.join(str(body.GetPath()).split('/')[2:])
    data['body_offset'] = [round(float(v), 6) for v in body_rel.ExtractTranslation()]
    if {'mujoco', 'gz'} & set(formats):
        shutil.rmtree(out / 'meshes', ignore_errors=True)  # written by the importer before usd2sdf
        try:
            sdf_path, link_pose = convert_sdf(out, asset, stage, meta, mass_props, data['changes'])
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
    data['status'] = status
    (out / simready.INFO).write_text(json.dumps(data, indent=2) + '\n')
    log('%s: %s' % (asset, ', '.join('%s %s' % kv for kv in sorted(status.items()))))
    return data
