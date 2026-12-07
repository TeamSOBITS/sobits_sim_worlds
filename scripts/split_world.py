#!/usr/bin/env python3
"""Split a world xacro into a shell and a layout (ADR 0006; migration tool).

Every top-level <include> of a model:// uri becomes a model of config/worlds/<world>.yaml (static or dynamic from
its <static>, else from the model's own model.sdf), with the comment lines right above it. The rest stays in
worlds/shells/<world>.world.xacro: walls, floor, doors, lights, plugins, and includes that are kept on purpose:
  - uris matching --keep (default: ground planes and doors),
  - includes inside xacro:if / xacro:unless / xacro:macro (they depend on xacro args),
  - includes whose pose or name uses ${...}.
Check the result with scripts/compare_world_layout.py before removing the old world file.

  python3 scripts/split_world.py worlds/rcw2026_arena.world.xacro
"""
import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.assets.sdf_models import model_roots  # noqa: E402
from sobits_sim_worlds.worldgen import layout  # noqa: E402

KEEP = r'ground_plane|door'
INCLUDE = re.compile(r'(?P<lead>(?:[ \t]*<!--(?:(?!-->).)*?-->[ \t]*\n)*)'  # comment lines right above
                     r'[ \t]*<include>(?P<body>.*?)</include>[ \t]*\n', re.S)
BLOCK_OPEN = re.compile(r'<xacro:(if|unless|macro)\b[^>]*?(/?)>')
BLOCK_CLOSE = re.compile(r'</xacro:(if|unless|macro)>')
POSE_NAMES = layout.POSE_FIELDS


def depth_at(text, pos):
    """How many xacro:if / unless / macro blocks are open at pos."""
    opened = sum(1 for m in BLOCK_OPEN.finditer(text, 0, pos) if not m.group(2))
    return opened - len(BLOCK_CLOSE.findall(text, 0, pos))


def tag(body, name):
    """Text of the first <name ...> element of body (attributes allowed)."""
    m = re.search(r'<%s(?:\s[^>]*)?>\s*(.*?)\s*</%s>' % (name, name), body, re.S)
    return m.group(1) if m else None


def relative_pose(body):
    """The frame a <pose relative_to=...> names, '' when none (the world)."""
    m = re.search(r'<pose\s[^>]*relative_to\s*=\s*[\'"]([^\'"]*)[\'"]', body)
    return m.group(1) if m else ''


def model_static(uri):
    """<static> of the model's own model.sdf (False when not found)."""
    model = uri[len('model://'):].split('/')[0]
    for root in model_roots():
        sdf = Path(root) / model / 'model.sdf'
        if sdf.is_file():
            m = re.search(r'<static>\s*(\w+)\s*</static>', sdf.read_text())
            return bool(m) and m.group(1).lower() in ('1', 'true')
    return False


def comment_lines(lead):
    """YAML comment lines from the XML comments above an include (banner rules dropped)."""
    out = []
    for c in re.findall(r'<!--(.*?)-->', lead, re.S):
        for line in c.strip('\n').splitlines():
            line = line.strip()
            if line and not re.fullmatch(r'[═─=\-\s]+', line):
                out.append(line)
    return out


def pose_yaml(raw):
    vals = raw.split()
    if len(vals) != 6:
        raise ValueError('pose %r is not x y z roll pitch yaw' % raw)
    keep = [(k, v) for k, v in zip(POSE_NAMES, vals) if k in ('x', 'y', 'z', 'yaw') or float(v) != 0.0]
    return '{%s}' % ', '.join('%s: %s' % kv for kv in keep)


def split(text, keep=KEEP):
    """(shell text, {kind: [(name, uri, pose_yaml, comments)]}, kept [(name, uri, why)])."""
    models = {k: [] for k in layout.KINDS}
    kept = []
    pieces, last = [], 0
    comments = [c.span() for c in re.finditer(r'<!--.*?-->', text, re.S)]
    uncommented = re.sub(r'<!--.*?-->', '', text, flags=re.S)
    referenced = set(re.findall(r'relative_to\s*=\s*[\'"]([^\'"]+)[\'"]', uncommented))
    for m in INCLUDE.finditer(text):
        at = m.start('body')
        if any(a <= at < b for a, b in comments):  # commented out: left as it is
            continue
        body = re.sub(r'<!--.*?-->', '', m.group('body'), flags=re.S)
        name, uri, raw_pose, static = tag(body, 'name'), tag(body, 'uri') or '', tag(body, 'pose'), tag(body, 'static')
        why = None
        if not uri.startswith('model://'):
            why = 'not a model:// uri'
        elif re.search(keep, uri):
            why = 'kept (--keep)'
        elif depth_at(text, m.start()):
            why = 'inside xacro:if / unless / macro'
        elif not name or '${' in body or '$(' in body:
            why = 'no literal name, or xacro expressions'
        elif relative_pose(body):
            why = 'pose relative to %s' % relative_pose(body)
        elif name in referenced:
            why = 'other poses are relative to it'
        if why:
            kept.append((name, uri, why))
            continue
        is_static = (static.lower() in ('1', 'true')) if static is not None else model_static(uri)
        kind = 'static' if is_static else 'dynamic'
        models[kind].append((name, uri, pose_yaml(raw_pose or '0 0 0 0 0 0'), comment_lines(m.group('lead'))))
        pieces.append(text[last:m.start()])
        last = m.end()
    pieces.append(text[last:])
    shell = re.sub(r'\n(?:[ \t]*\n){2,}', '\n\n', ''.join(pieces))
    return shell, models, kept


def layout_yaml(world, shell_name, models):
    lines = ['# World layout (ADR 0006): the models of %s, placed in the shell worlds/shells/%s.world.xacro.'
             % (world, shell_name),
             '# Generated by scripts/split_world.py from worlds/%s.world.xacro; edit freely.' % world,
             '# Poses: x / y / z in metres, roll / pitch / yaw in radians (missing fields are 0).',
             'shell: %s' % shell_name]
    for kind in layout.KINDS:
        if not models[kind]:
            continue
        lines.append('%s:' % kind)
        for name, uri, pose, comments in models[kind]:
            lines += ['  # ' + c for c in comments]
            lines.append('  %s: {uri: "%s", pose: %s}' % (name, uri, pose))
    return '\n'.join(lines) + '\n'


def shell_note(shell, world):
    note = ('<!-- Shell of %s (ADR 0006): walls, floor, doors, lights. The furniture and objects are in '
            'config/worlds/%s.yaml. -->\n' % (world, world))
    m = re.search(r'<sdf\b', shell)
    return shell[:m.start()] + note + shell[m.start():] if m else note + shell


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('world', type=Path, help='worlds/<world>.world.xacro')
    ap.add_argument('--name', help='world name (default: the file stem)')
    ap.add_argument('--keep', default=KEEP, help='regex of uris that stay in the shell (default %(default)s)')
    ap.add_argument('--shells-dir', type=Path, default=layout.SHELLS_DIR)
    ap.add_argument('--layouts-dir', type=Path, default=layout.LAYOUTS_DIR)
    ap.add_argument('--dry-run', action='store_true', help='print the result, write nothing')
    args = ap.parse_args(argv)
    world = args.name or args.world.name.split('.')[0]
    shell, models, kept = split(args.world.read_text(), args.keep)
    shell = shell_note(shell, world)
    text = layout_yaml(world, world, models)
    for name, uri, why in kept:
        print('shell keeps %-22s %-32s %s' % (name, uri, why))
    print('layout: %d static, %d dynamic' % (len(models['static']), len(models['dynamic'])))
    if args.dry_run:
        print(text)
        return 0
    args.shells_dir.mkdir(parents=True, exist_ok=True)
    args.layouts_dir.mkdir(parents=True, exist_ok=True)
    (args.shells_dir / (world + layout.SHELL_EXT)).write_text(shell)
    (args.layouts_dir / (world + '.yaml')).write_text(text)
    print('wrote %s and %s' % (args.shells_dir / (world + layout.SHELL_EXT), args.layouts_dir / (world + '.yaml')))
    return 0


if __name__ == '__main__':
    sys.exit(main())
