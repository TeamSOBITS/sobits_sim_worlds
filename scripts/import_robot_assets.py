#!/usr/bin/env python3
"""Copy urdf2usd_ros robot USD / MJCF into export/ and write provenance.

Layout: export/usd/robots/<robot>/<robot>.usd + <robot>/ (package dir)
+ <robot>_ros2_control.yaml (controller_manager config the USD's ROS2_Control graph loads),
export/mjcf/robots/<robot>/<robot>.xml, export/robots/<robot>.json, and <robot>.manifest.json (flanges) in both robot
dirs; the end effectors urdf2usd_ros export_end_effectors.py exported for the robot (<source-dir>/end_effectors/
<type>_<side>/, sensors <type>_<mount>/) -> export/usd|mjcf/end_effectors/ (sobits_sim_worlds end_effectors.py composes them).
Example (IsaacLab venv python gives pxr for the reference check):
  python3 scripts/import_robot_assets.py --robot sobit_home
"""
import argparse
import datetime
import hashlib
import json
import re
import shutil
import sys
from pathlib import Path
try:
    from defusedxml import ElementTree as ET
except ImportError:
    import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import layout  # noqa: E402
from sobits_sim_worlds.assets.layout import git  # noqa: E402

SRC = layout.PKG.parent


def find_descriptor(robot, description_dir):
    """Path of <robot>.robot.yaml (sobits_robot_descriptor, else glob)."""
    if description_dir:
        hits = sorted(Path(description_dir).rglob('%s.robot.yaml' % robot))
        return hits[0] if hits else None
    try:
        sys.path.append(str(SRC / 'sobits_robot_descriptor'))
        from sobits_robot_descriptor import resolve_path
        return Path(resolve_path(robot))
    except Exception:  # not importable / not installed: scan src/
        hits = sorted(SRC.glob('*/*_description/config/%s.robot.yaml' % robot))
        return hits[0] if hits else None


def postprocess(robot_dir):
    """postprocess_usd.py on the copied robot layers (articulation sleep off), once at import."""
    try:
        from sobits_sim_worlds.export import usd_postprocess as postprocess_usd
    except ImportError:
        print('note: pxr not importable; run  python3 scripts/postprocess_usd.py %s  with the IsaacLab venv'
              % robot_dir)
        return
    for f in postprocess_usd.find_usd([robot_dir]):
        postprocess_usd.process(f)


def isaac_version(usd):
    """Isaac Sim version from a content URL in the layer, else None."""
    try:
        from pxr import Sdf, Usd  # noqa: F401 (registers formats)
        text = Sdf.Layer.FindOrOpen(str(usd)).ExportToString()
    except Exception:
        return None
    m = re.search(r'Assets/Isaac/(\d+\.\d+(?:\.\d+)?)/', text)
    return m.group(1) if m else None


def get_mjcf_refs(mjcf):
    """Relative paths (from the MJCF's dir) of the files it references.

    <compiler meshdir/texturedir/assetdir> prefix mesh/hfield/skin and texture files; assetdir is the
    fallback for both. Absolute file= paths would not survive the copy, so they are an error.
    """
    root = ET.parse(mjcf).getroot()
    comp = root.find('compiler')
    get = (lambda k: comp.get(k)) if comp is not None else (lambda k: None)
    asset = get('assetdir') or ''
    dirs = {'mesh': get('meshdir') or asset, 'hfield': get('meshdir') or asset,
            'skin': get('meshdir') or asset, 'texture': get('texturedir') or asset}
    refs = set()
    for elem in root.iter():
        f = elem.get('file')
        if not f:
            continue
        if Path(f).is_absolute():
            sys.exit(f'error: absolute file path {f} in {mjcf}; make it relative to the MJCF or its meshdir')
        refs.add(str(Path(dirs.get(elem.tag, '')) / f))
    return refs


def copy_mjcf_with_refs(mjcf, dest, robot, keep=()):
    """Copy MJCF and only the files it references (checked before dest is replaced; keep: files of dest kept)."""
    refs = get_mjcf_refs(mjcf)
    missing = [r for r in refs if not (mjcf.parent / r).is_file()]
    if missing:
        sys.exit(f'error: referenced file(s) missing: {", ".join(sorted(missing))} (from {mjcf})')
    kept = {k: (dest / k).read_bytes() for k in keep if (dest / k).is_file()}
    shutil.rmtree(dest, ignore_errors=True)
    dest.mkdir(parents=True)
    for k, data in kept.items():
        (dest / k).write_bytes(data)
    shutil.copyfile(mjcf, dest / ('%s.xml' % robot))
    for ref in refs:  # keep the relative layout so meshdir/texturedir still resolve
        (dest / ref).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(mjcf.parent / ref, dest / ref)


def copy_end_effectors(source, mounts, export):
    """export/<fmt>/end_effectors/<type>_<side>/ of every end effector in the manifest's mounts; {dir: files}."""
    out = {}
    for flanges in mounts.values():
        for f in flanges.values():
            usd = source / f['asset']
            name = usd.parent.name
            for fmt in ('usd', 'mjcf'):
                dest = export / fmt / 'end_effectors' / name
                if fmt == 'usd':
                    copy_usd(usd, usd.parent / usd.stem, dest, usd.stem)
                    postprocess(dest)
                    for extra in (usd.with_suffix('.manifest.json'), usd.parent / ('%s_ros2_control.yaml' % usd.stem)):
                        if extra.is_file():  # sensors have no controllers
                            shutil.copyfile(extra, dest / extra.name)
                else:
                    copy_mjcf_with_refs(usd.with_suffix('.xml'), dest, usd.stem)
                out.setdefault(name, []).append((dest / (usd.stem + ('.usd' if fmt == 'usd' else '.xml')))
                                                .relative_to(export).as_posix())
            print('end effector: %s' % name)
    return out


def copy_usd(usd, pkg_dir, dest, robot):
    """Copy wrapper + package dir; keep references resolvable."""
    shutil.rmtree(dest, ignore_errors=True)
    dest.mkdir(parents=True)
    shutil.copyfile(usd, dest / usd.name)
    if pkg_dir.is_dir():
        shutil.copytree(pkg_dir, dest / pkg_dir.name)
    try:
        from pxr import Sdf, Usd  # noqa: F401 (registers formats)
    except ImportError:
        print('warning: pxr missing, reference check skipped')
        return
    layer = Sdf.Layer.FindOrOpen(str(dest / usd.name))
    bad = []

    def walk(spec):
        for child in spec.nameChildren:
            walk(child)
        for lst in (spec.referenceList, spec.payloadList):
            for item in lst.GetAddedOrExplicitItems():
                p = item.assetPath
                if p and '://' not in p and not (dest / p).exists():
                    bad.append((spec.path, p))
    walk(layer.pseudoRoot)
    if bad:
        sys.exit('error: unresolvable references after copy: %s' % bad[:3])


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robot', required=True)
    ap.add_argument('--usd', type=Path,
                    help='wrapper .usd (default <source-dir>/<robot>.usd)')
    ap.add_argument('--mjcf', type=Path,
                    help='MJCF .xml (default <source-dir>/<robot>.xml)')
    ap.add_argument('--source-dir', type=Path,
                    default=SRC / 'urdf2usd_ros' / 'output')
    ap.add_argument('--description-dir', type=Path,
                    help='robot description package (default: descriptor)')
    ap.add_argument('--export-dir', type=Path, default=layout.EXPORT_DIR)
    ap.add_argument('--urdf2usd-dir', type=Path, default=SRC / 'urdf2usd_ros',
                    help='urdf2usd_ros checkout that converted the robot (its commit goes into the provenance)')
    args = ap.parse_args(argv)
    robot, export = args.robot, args.export_dir.resolve()
    usd = (args.usd or args.source_dir / ('%s.usd' % robot)).resolve()
    mjcf = (args.mjcf or args.source_dir / ('%s.xml' % robot)).resolve()
    if not usd.is_file() and not mjcf.is_file():
        sys.exit('error: neither %s nor %s exists' % (usd, mjcf))

    prov = {'robot_id': robot}
    if usd.is_file():
        rdir = layout.robot_dir('usd', robot)
        copy_usd(usd, usd.parent / usd.stem, export / rdir, robot)
        postprocess(export / rdir)
        prov['usd'] = (rdir / usd.name).as_posix()
        prov['isaac_sim'] = isaac_version(usd)
        print('usd:  %s' % prov['usd'])
        yaml = usd.parent / ('%s_ros2_control.yaml' % robot)
        if yaml.is_file():
            shutil.copyfile(yaml, export / rdir / yaml.name)
            prov['ros2_control'] = (rdir / yaml.name).as_posix()
            print('ros2_control: %s (ControlManager.inputs:controllerConfig names it relative to the USD)'
                  % prov['ros2_control'])
    else:
        print('warning: %s missing, USD skipped' % usd)
    manifest = usd.with_suffix('.manifest.json')
    if manifest.is_file():
        for fmt in ('usd', 'mjcf'):
            (export / layout.robot_dir(fmt, robot)).mkdir(parents=True, exist_ok=True)
            shutil.copyfile(manifest, export / layout.robot_dir(fmt, robot) / ('%s.manifest.json' % robot))
        mounts = json.loads(manifest.read_text()).get('mounts') or {}
        prov['end_effectors'] = copy_end_effectors(args.source_dir.resolve(), mounts, export)
    if mjcf.is_file():
        rdir = layout.robot_dir('mjcf', robot)
        copy_mjcf_with_refs(mjcf, export / rdir, robot, keep=['%s.manifest.json' % robot])
        prov['mjcf'] = (rdir / ('%s.xml' % robot)).as_posix()
        print('mjcf: %s' % prov['mjcf'])
    else:
        print('warning: %s missing, MJCF skipped' % mjcf)

    desc = find_descriptor(robot, args.description_dir)
    if desc and desc.is_file():
        pkg = desc.parent.parent
        prov['description'] = {
            'package': pkg.name,
            'repo': git(pkg, 'remote', 'get-url', 'origin'),
            'sha': git(pkg, 'rev-parse', 'HEAD'),
            'describe': git(pkg, 'describe', '--always', '--dirty'),
            'descriptor': desc.name,
            'descriptor_sha256': hashlib.sha256(
                desc.read_bytes()).hexdigest()}
    else:
        print('warning: descriptor for %s not found (--description-dir)'
              % robot)
    u2u = args.urdf2usd_dir
    prov['urdf2usd_ros'] = {'sha': git(u2u, 'rev-parse', 'HEAD'),
                            'describe': git(u2u, 'describe', '--always',
                                            '--dirty')}
    prov['date'] = datetime.datetime.now().astimezone().isoformat(
        timespec='seconds')
    out = export / layout.robot_json(robot)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(prov, indent=2) + '\n')
    print('provenance: %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
