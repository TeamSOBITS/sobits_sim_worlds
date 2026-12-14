#!/usr/bin/env python3
"""Export sobits_sim_worlds worlds/models to USD (Isaac Sim) and MJCF.

A world layout (config/worlds, ADR 0006) has its shell expanded and converted to <fmt>/shells/, the models it
places exported to <fmt>/models/ when missing, and then its world composed into sdf/, usd/ and mjcf/ where a full
world export was (worldgen.compose; launches compose again from the shells, so layout edits need no re-export).
Any other world xacro is expanded to SDF, then sdf2usd / sdf2mjcf run as
subprocesses (binaries from env SDF2USD_BIN / SDF2MJCF_BIN). If env
USD_PATH is set, $USD_PATH/lib is prepended to LD_LIBRARY_PATH for sdf2usd
(e.g. USD_PATH=/opt/openusd-25.05). sdf2mjcf gets --use-quat,
--plane-as-box and --convex-decomposition (CoACD) unless disabled, and
--max-hull-vertices 64 (export.MJCF_MAX_HULL_VERTICES). The USD postprocess (floor collider, sky, articulation
sleep) needs pxr: without it here, env USD_PYTHON names a python that has it (e.g. ~/venvs/simready/bin/python).

Usage:
  USD_PATH=/opt/openusd-25.05 \\
  SDF2USD_BIN=<colcon_ws>/src/gz-usd/build-2505/bin/sdf2usd \\
  SDF2MJCF_BIN=~/venvs/sdf2mjcf/bin/sdf2mjcf USD_PYTHON=~/venvs/simready/bin/python \\
  python3 scripts/export_sim_formats.py --closed both --models --out export

Selection examples:
  --formats usd                         only USD
  --formats mjcf                        only MJCF
  --no-worlds --models rcw26_shelf rcw26_door    two models only
"""
import argparse
import os
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets import fuel, layout, sdf_models  # noqa: E402
from sobits_sim_worlds.launch_utils import expand_world, resolve_world_path, world_names, world_stem  # noqa: E402
from sobits_sim_worlds.worldgen import compose, layout as world_layout  # noqa: E402
from sobits_sim_worlds.assets.sdf_models import model_roots, resolve_uri  # noqa: E402
from sobits_sim_worlds.export import MJCF_MAX_HULL_VERTICES  # noqa: E402

PKG = layout.PKG
FORMATS = layout.CONVERTED
LINTED = set()  # (model, link) pairs already reported


def world_file(name):
    try:
        return Path(resolve_world_path(name, PKG / 'worlds'))
    except FileNotFoundError as exc:
        sys.exit(f'error: {exc}')


def is_static(model, inherited=False):
    tag = model.find('static')
    if tag is None or not (tag.text or '').strip():
        return inherited
    return tag.text.strip().lower() in ('true', '1')


def lint_inertia(sdf, paths):
    """Warn about non-static links with a missing or partial <inertial>.

    Includes resolve to their own model file; LINTED dedupes across runs.
    """
    try:
        root = ET.parse(sdf).getroot()
    except (ET.ParseError, OSError):
        return

    def check(model, static):
        static = is_static(model, static)
        name = model.get('name', '?')
        for link in model.findall('link'):
            inertial = link.find('inertial')
            key = (name, link.get('name'))
            if static or key in LINTED:
                continue
            LINTED.add(key)
            if inertial is None:
                why = 'no <inertial>; mass 1 kg, identity tensor assumed'
            elif (inertial.find('mass') is not None
                  and inertial.find('inertia') is None):
                why = 'mass without <inertia>; identity tensor assumed'
            else:
                continue
            print('WARNING: %s link %s: %s (unrealistic dynamics)'
                  % (name, link.get('name'), why))
        for child in model.findall('model'):
            check(child, static)

    for parent in [root] + list(root.iter('world')):
        for model in parent.findall('model'):
            check(model, False)
    for inc in root.iter('include'):
        uri = (inc.findtext('uri') or '').strip()
        if is_static(inc):
            continue
        try:
            lint_inertia(resolve_uri(uri, paths), paths)
        except RuntimeError:
            continue


# Both converters cap friction at the floor's (world_common.xacro): a floor contact never gets more
MAX_FRICTION = 1.0


def converter_cmd(fmt, paths, src, dst, args):
    if fmt == 'usd':
        cmd = [os.environ.get('SDF2USD_BIN', 'sdf2usd'), '--max-friction', str(MAX_FRICTION)]
    else:
        cmd = [os.environ.get('SDF2MJCF_BIN', 'sdf2mjcf'), '--use-quat', '--max-friction', str(MAX_FRICTION)]
        if not args.no_plane_as_box:
            cmd.append('--plane-as-box')
        if not args.no_convex_decomposition:
            cmd.append('--convex-decomposition')
        if args.coacd_threshold is not None:
            cmd += ['--coacd-threshold', str(args.coacd_threshold)]
        if args.mesh_inertia_shell:
            cmd.append('--mesh-inertia-shell')
        if args.max_hull_vertices:
            cmd += ['--max-hull-vertices', str(args.max_hull_vertices)]
    for p in paths:
        cmd += ['--model-path', str(p)]
    return cmd + [str(src), str(dst)]


def run(job, dry, capture):
    """Run one conversion job in place: sets job['ok'], job['secs'] (and job['log'] when capture)."""
    cmd, cwd = job['cmd'], job['dst'].parent
    line = '$ (cd %s && %s)' % (cwd, ' '.join(cmd))
    if dry:
        print(line, flush=True)
        job.update(ok=True, secs=0.0)
        return
    if not capture:
        print(line, flush=True)
    cwd.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    try:
        proc = subprocess.run(cmd, cwd=cwd, env=job['env'], text=True,
                              **(dict(stdout=subprocess.PIPE, stderr=subprocess.STDOUT) if capture else {}))
        ok, log = proc.returncode == 0, proc.stdout
    except OSError as err:
        ok, log = False, 'error: %s\n' % err
        if not capture:
            print(log, end='', file=sys.stderr)
    job.update(ok=ok, secs=time.monotonic() - start)
    if capture:  # one block per job so parallel converters do not interleave
        print(line + '\n' + (log or ''), end='' if (log or '').endswith('\n') else '\n', flush=True)


def run_jobs(jobs, n, dry):
    """World USD jobs run one after another (they all write the shared usd/materials/); the others (MJCF,
    model USDs, which keep their materials in usd/models/<model>/) use n workers."""
    serial = [j for j in jobs if j['fmt'] == 'usd' and not j['model']]
    pooled = [j for j in jobs if j not in serial]
    if n <= 1 or dry:
        for j in jobs:
            run(j, dry, capture=False)
        return
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(n) as pool:
        lane = pool.submit(lambda: [run(j, dry, True) for j in serial])
        for f in [pool.submit(run, j, dry, True) for j in pooled] + [lane]:
            f.result()


def convert(name, src, args, out, paths, env, results, model=False, dst_file=None):
    """Queue src SDF -> each format under out; the job dicts are the result rows (filled by run_jobs).
    dst_file(fmt, name): the relative output path (default: assets.layout.model_file or world_file)."""
    dst_file = dst_file or (layout.model_file if model else layout.world_file)
    for fmt in args.formats:
        dst = out / dst_file(fmt, name)
        cenv = env
        if fmt == 'usd' and os.environ.get('USD_PATH'):
            lib = os.path.join(os.environ['USD_PATH'], 'lib')
            cenv = dict(env, LD_LIBRARY_PATH=os.pathsep.join(
                filter(None, [lib, env.get('LD_LIBRARY_PATH', '')])))
        results.append({'name': name, 'fmt': fmt, 'dst': dst, 'env': cenv, 'model': model, 'src': src,
                        'cmd': converter_cmd(fmt, paths, src, dst, args)})


def localize_fuel(sdf, tag, out):
    """Converter input for sdf: the published SDF keeps its Fuel URLs, the converters (no Fuel support)
    get a copy whose Fuel includes point to local copies of the models (fuel.localize)."""
    text, urls = fuel.localize(sdf.read_text(), out / '.cache' / 'fuel')
    if not urls:
        return sdf
    src = out / '.cache' / (tag + '.fuel.sdf')
    src.write_text(text)
    print('fuel: %d include(s) from the Fuel cache: %s' % (len(urls), ', '.join(sorted(set(urls)))), flush=True)
    return src


def export_world(name, closed, args, out, paths, env, results):
    path = world_file(name)
    tag = world_stem(name) + ('_closed' if closed else '')
    start = time.monotonic()
    xacro_args = {'closed': 'true'} if closed else {}
    try:
        expanded = Path(expand_world(str(path), xacro_args))
    except RuntimeError as exc:
        print('error: %s' % exc, file=sys.stderr)
        results.append({'name': tag, 'fmt': 'sdf', 'ok': False, 'secs': time.monotonic() - start})
        return
    sdf = out / layout.world_file('sdf', tag)
    sdf.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(expanded, sdf)
    if expanded != path:
        os.unlink(expanded)
    results.append({'name': tag, 'fmt': 'sdf', 'ok': True, 'secs': time.monotonic() - start})
    lint_inertia(sdf, paths)
    print('expanded %s -> %s' % (path.name, sdf), flush=True)
    src = sdf if args.dry_run else localize_fuel(sdf, tag, out)
    convert(tag, src, args, out, paths, env, results)
    if args.keep_sdf and not args.dry_run:
        for fmt in args.formats:
            d = out / layout.world_dir(fmt, tag)
            d.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(sdf, d / sdf.name)


def export_shell(lay, closed, args, out, paths, env, results):
    """Queue a layout's shell (expanded with closed) -> sdf/shells/<shell tag>.sdf and each format's shell file."""
    _, _, stag = world_layout.variant(lay, closed)
    start = time.monotonic()
    sdf = out / layout.shell_file('sdf', stag)
    sdf.parent.mkdir(parents=True, exist_ok=True)
    try:
        sdf.write_text(world_layout.expand_shell(lay, closed))
    except (RuntimeError, OSError) as exc:
        print('error: shell %s: %s' % (lay.shell_path(), exc), file=sys.stderr)
        results.append({'name': 'shells/' + stag, 'fmt': 'sdf', 'ok': False, 'secs': time.monotonic() - start})
        return
    results.append({'name': 'shells/' + stag, 'fmt': 'sdf', 'ok': True, 'secs': time.monotonic() - start})
    lint_inertia(sdf, paths)
    print('expanded shell %s -> %s' % (lay.shell_path().name, sdf), flush=True)
    src = sdf if args.dry_run else localize_fuel(sdf, 'shell_' + stag, out)
    convert(stag, src, args, out, paths, env, results, dst_file=layout.shell_file)
    for job in results[-len(args.formats):]:
        job['name'] = 'shells/' + stag


def compose_worlds(worlds, args, out, paths, results):
    """Write layouts/<world>.yaml (extends resolved) and compose each (layout, closed) world from the exported shells
    and models: sdf/<tag>.sdf (Fuel URLs kept) and each format's world file, where a full world export was."""
    failed = {(r['name'], r['fmt']) for r in results if not r.get('ok', True)}
    for lay in {lay.name: lay for lay, _ in worlds}.values():
        path = out / layout.layout_file(lay.name)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(world_layout.dump(lay))
    for lay, closed in worlds:
        _, tag, stag = world_layout.variant(lay, closed)
        for fmt in ('sdf',) + tuple(args.formats):
            start = time.monotonic()
            if ('shells/' + stag, 'sdf') in failed or ('shells/' + stag, fmt) in failed:
                ok, err = False, 'its shell failed'
            else:
                try:
                    path = compose.world(fmt, lay, closed, out)
                    ok, err = True, ''
                    if fmt == 'sdf':
                        lint_inertia(path, paths)
                except (OSError, ValueError, RuntimeError, ET.ParseError) as exc:
                    ok, err = False, str(exc)
            if err:
                print('error: compose %s %s: %s' % (tag, fmt, err), file=sys.stderr)
            results.append({'name': tag, 'fmt': fmt, 'ok': ok, 'secs': time.monotonic() - start})


def model_dirs(names=None):
    """This package's models; named models are also looked up in the other resource dirs."""
    found = {p.name: p for p in (PKG / 'models').iterdir() if p.is_dir()}
    for d in model_roots():
        for name in names or []:
            if name not in found and (d / name).is_dir():
                found[name] = d / name
    return [found[n] for n in sorted(found)]


def export_models(args, out, paths, env, results, extra=(), fuel_models=None):
    """--models (none named: all of this package's) plus extra (named models of any resource dir, or Fuel models
    of fuel_models {exported name: Fuel URL}, converted from a local copy of the Fuel cache)."""
    fuel_models = fuel_models or {}
    for name in sorted(set(extra) & set(fuel_models)):
        try:
            sdf = sdf_models.model_sdf(fuel.local_model(fuel_models[name], out / '.cache' / 'fuel'))
        except (RuntimeError, subprocess.SubprocessError) as exc:
            print('error: Fuel model %s: %s' % (name, exc), file=sys.stderr)
            sdf = None
        if sdf is None:
            results.append({'name': name, 'fmt': 'sdf', 'ok': False, 'secs': 0.0})
            continue
        lint_inertia(sdf, paths)
        convert(name, sdf, args, out, paths, env, results, model=True)
    extra = set(extra) - set(fuel_models)
    selected = None if args.models == [] else set(args.models or []) | set(extra)
    dirs = model_dirs(sorted(set(args.models or []) | set(extra)))
    for name in sorted(set(extra) - {d.name for d in dirs}):
        print('error: layout model %s is in no model root' % name, file=sys.stderr)
        results.append({'name': name, 'fmt': 'sdf', 'ok': False, 'secs': 0.0})
    for mdir in dirs:
        if selected is not None and mdir.name not in selected:
            continue
        sdf = sdf_models.model_sdf(mdir)
        if sdf is None:
            results.append({'name': mdir.name, 'fmt': 'sdf', 'ok': False, 'secs': 0.0})
            continue
        lint_inertia(sdf, paths)
        convert(mdir.name, sdf, args, out, paths, env, results, model=True)


def postprocess_usd(files):
    """PhysX-only settings (postprocess_usd.py) on the USDs this run wrote, in this python or env USD_PYTHON's; an
    export without them has solid floor slabs a robot spawns inside, so a missing pxr is an error."""
    try:
        from sobits_sim_worlds.export import usd_postprocess as postprocess_usd
    except ImportError:
        if not os.environ.get('USD_PYTHON'):
            sys.exit('error: pxr not importable; set USD_PYTHON to a python with pxr (postprocess_usd.py %s)'
                     % ' '.join(map(str, files)))
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'postprocess_usd.py')
        subprocess.run([os.path.expanduser(os.environ['USD_PYTHON']), script] + [str(f) for f in files], check=True)
        return
    n = 0
    for f in files:
        result = postprocess_usd.process(f)  # (sleep-disabled prims, floor, sky, floor friction, rate), None if unopenable
        if result:
            n += len(result[0])
    print('postprocess: articulation sleep disabled on %d prim(s)' % n)


def parse_args(argv):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--worlds', nargs='+', metavar='NAME',
                    help='worlds to export (default: all in worlds/)')
    ap.add_argument('--closed', choices=('false', 'true', 'both'),
                    default='false', help="xacro 'closed' arg")
    ap.add_argument('--formats', default='usd,mjcf',
                    help='comma list of usd,mjcf')
    ap.add_argument('--models', nargs='*', metavar='NAME',
                    help='also export models/ dirs: all if no NAME given')
    ap.add_argument('--no-worlds', action='store_true',
                    help='skip worlds (use with --models)')
    ap.add_argument('--mesh-inertia-shell', action='store_true',
                    help='pass --mesh-inertia-shell to sdf2mjcf; '
                    'needs MuJoCo >= 3.2.5')
    ap.add_argument('--no-plane-as-box', action='store_true',
                    help='do not pass --plane-as-box to sdf2mjcf')
    ap.add_argument('--no-convex-decomposition', action='store_true',
                    help='do not pass --convex-decomposition (CoACD) to '
                    'sdf2mjcf')
    ap.add_argument('--coacd-threshold', type=float, metavar='F',
                    help='forward --coacd-threshold F to sdf2mjcf')
    ap.add_argument('--max-hull-vertices', type=int, default=MJCF_MAX_HULL_VERTICES, metavar='N',
                    help='forward --max-hull-vertices N to sdf2mjcf (default %(default)s; 0: no limit)')
    ap.add_argument('--out', type=Path, default=layout.EXPORT_DIR)
    ap.add_argument('--dry-run', action='store_true',
                    help='print converter commands; only expand xacro')
    ap.add_argument('--jobs', '-j', type=int, default=min(4, os.cpu_count() or 1),
                    help='parallel conversions (world USDs run one at a time: '
                    'they share usd/materials/); default %(default)s')
    ap.add_argument('--keep-sdf', action='store_true',
                    help='also copy the expanded SDF next to the outputs')
    args = ap.parse_args(argv)
    known = {d.name for d in model_dirs(args.models)}
    unknown = [m for m in args.models or [] if m not in known]
    if unknown:
        ap.error('unknown model(s): %s' % ', '.join(unknown))
    args.formats = [f for f in args.formats.split(',') if f]
    bad = [f for f in args.formats if f not in FORMATS]
    if bad:
        ap.error('unknown format(s): %s' % ', '.join(bad))
    return args


def stale_binary(binary):
    """Warning text when a converter binary is older than the last commit touching its repository's sources (the
    publisher records the repository HEAD, not the binary: a stale build/ once exported restitution 1 everywhere)."""
    path = shutil.which(binary) or binary
    try:
        built = Path(path).resolve().stat().st_mtime
    except OSError:
        return None
    repo = next((d for d in Path(path).resolve().parents if (d / '.git').exists()), None)
    if repo is None:
        return None
    last = layout.git(repo, 'log', '-1', '--format=%ct', '--', 'src', 'include', 'CMakeLists.txt')
    if last and float(last) > built:
        return ('WARNING: %s was built before the last source commit of %s (%s); rebuild it or point the env var at '
                'a current build' % (path, repo.name, layout.git(repo, 'log', '-1', '--format=%h %s', '--', 'src')))
    return None


def main(argv=None):
    args = parse_args(argv)
    for var, default in (('SDF2USD_BIN', 'sdf2usd'), ('SDF2MJCF_BIN', 'sdf2mjcf')):
        warning = stale_binary(os.environ.get(var, default))
        if warning:
            print(warning, file=sys.stderr)
    out = args.out.resolve()
    paths = model_roots()
    env = dict(os.environ)
    joined = os.pathsep.join(str(p) for p in paths)
    for var in ('SDF_PATH', 'GZ_SIM_RESOURCE_PATH'):
        env[var] = os.pathsep.join(filter(None, [joined, env.get(var, '')]))
    print('command: ' + ' '.join(['export_sim_formats.py'] + sys.argv[1:]))
    print('resource dirs:\n  ' + '\n  '.join(map(str, paths)))

    results = []
    states = {'false': [False], 'true': [True], 'both': [False, True]}
    layouts, shells = [], set()
    for name in [] if args.no_worlds else args.worlds or world_names(PKG / 'worlds'):
        if world_layout.exists(name):  # ADR 0006: the shell is converted, the world composed after
            lay = world_layout.load(name)
            for closed in states[args.closed]:
                variant = world_layout.variant(lay, closed)
                if (closed and not variant[0]) or any(world_layout.variant(*w)[1] == variant[1] for w in layouts):
                    continue  # no closed variant, or the layout fixes closed (done already)
                layouts.append((lay, variant[0]))
                if variant[2] not in shells:
                    shells.add(variant[2])
                    export_shell(lay, variant[0], args, out, paths, env, results)
            continue
        has_arg = 'name="closed"' in world_file(name).read_text()
        for closed in states[args.closed]:
            if closed and not has_arg:  # a full world file without a closed variant
                continue
            export_world(name, closed, args, out, paths, env, results)
    # what the worlds place, and what their tasks (config/tasks) place in them: a launch with task:= needs both
    from types import SimpleNamespace
    from sobits_sim_worlds.scene import spec
    placing = [lay for lay, _ in layouts]
    placing += [SimpleNamespace(models=[e for e in task.models + task.pool if e.get('uri')])
                for name in {lay.name for lay in placing} for task in spec.tasks_of(name)]
    placed = compose.model_uris(placing)
    fuel_models = compose.fuel_uris(placing)
    named = set(args.models or [])
    needed = sorted({n for fmt in args.formats for n in compose.missing_models(fmt, placed, out)} - named)
    if needed:  # models the layouts and their tasks place that have no export yet (aws, wrc, ycb, ... included)
        print('layout and task models without an export: %s' % ', '.join(needed))
    if args.models is not None or needed:
        export_models(args, out, paths, env, results, extra=needed, fuel_models=fuel_models)
    run_jobs([r for r in results if 'cmd' in r], args.jobs, args.dry_run)
    written = [r['dst'] for r in results if r.get('fmt') == 'usd' and r.get('ok') and 'dst' in r]
    if written and not args.dry_run:
        postprocess_usd(written)
    if not args.dry_run:  # textures, sky colour, lights (export.mjcf_postprocess)
        from sobits_sim_worlds.export import mjcf_postprocess
        from sobits_sim_worlds.export.sky import background_of
        for r in results:
            if r.get('fmt') == 'mjcf' and r.get('ok') and 'dst' in r and Path(r['dst']).is_file():
                world = not r['model']
                mjcf_postprocess.process(r['dst'], sky=background_of(r['src']) if world else None,
                                         mujoco=mjcf_postprocess.mujoco_of(r['src']) if world else (),
                                         lights=mjcf_postprocess.lights_of(r['src']) if world else None)
    if layouts and not args.dry_run:
        compose_worlds(layouts, args, out, paths, results)

    print('\n%-36s %-5s %-5s %8s' % ('target', 'fmt', 'ok', 'seconds'))
    for r in results:
        print('%-36s %-5s %-5s %8.1f' % (r['name'], r['fmt'], 'ok' if r['ok'] else 'FAIL', r['secs']))
    return 0 if all(r['ok'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
