#!/usr/bin/env python3
"""Compare a world xacro with its shell + layout (ADR 0006; migration check).

Expands the old world and composes the layout (layout.compose_sdf) for each `closed` value, then compares the
world-level elements by kind and name: models and includes (uri, effective static, pose within 1e-6), lights,
plugins, physics and the rest (canonical XML). Order does not matter. Exit 1 on any difference.

  python3 scripts/compare_world_layout.py worlds/rcw2026_arena.world.xacro rcw2026_arena
  python3 scripts/compare_world_layout.py <(git show HEAD:worlds/rcw2026_arena.world.xacro) rcw2026_arena
"""
import argparse
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.worldgen import layout  # noqa: E402
from split_world import model_static  # noqa: E402


def canon(el):
    """Whitespace-insensitive XML text of an element."""
    el = ET.fromstring(ET.tostring(el))
    for e in el.iter():
        e.text = (e.text or '').strip() or None
        e.tail = None
    return ET.tostring(el, encoding='unicode')


def entities(sdf_text):
    """{(kind, name): value} of the world's children."""
    world = ET.fromstring(sdf_text).find('world')
    out = {('world', 'name'): world.get('name')}
    counts = {}
    for el in world:
        if el.tag == 'include':
            name = (el.findtext('name') or '').strip()
            uri = (el.findtext('uri') or '').strip()
            st = el.findtext('static')
            static = st.strip().lower() in ('1', 'true') if st is not None else model_static(uri)
            pose = tuple(float(v) for v in (el.findtext('pose') or '0 0 0 0 0 0').split())
            out[('model', name)] = ('include', uri, static, pose)
        elif el.tag in ('model', 'light', 'actor'):
            out[(el.tag if el.tag != 'model' else 'model', el.get('name'))] = canon(el)
        else:
            key = el.get('name') or el.get('filename') or ''
            counts[(el.tag, key)] = counts.get((el.tag, key), 0) + 1
            out[(el.tag, '%s#%d' % (key, counts[(el.tag, key)]))] = canon(el)
    return out


def same(a, b):
    if isinstance(a, tuple) and isinstance(b, tuple) and a[0] == b[0] == 'include':
        return a[1:3] == b[1:3] and len(a[3]) == len(b[3]) and all(abs(x - y) <= 1e-6 for x, y in zip(a[3], b[3]))
    return a == b


def compare(old_text, new_text):
    old, new = entities(old_text), entities(new_text)
    problems = []
    for key in sorted(set(old) | set(new), key=str):
        if key not in new:
            problems.append('missing in layout world: %s %s' % key)
        elif key not in old:
            problems.append('only in layout world: %s %s' % key)
        elif not same(old[key], new[key]):
            problems.append('differs: %s %s\n    old %s\n    new %s'
                            % (key + (str(old[key])[:300], str(new[key])[:300])))
    return problems, len(old)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('old', help='the old world xacro')
    ap.add_argument('layout', help='layout name or file')
    ap.add_argument('--closed', default='false,true', help='closed values to check (default %(default)s)')
    args = ap.parse_args(argv)
    lay = layout.load(args.layout)
    old_src = Path(args.old).read_text()
    failed = False
    for closed in args.closed.split(','):
        with tempfile.NamedTemporaryFile('w', suffix='.world.xacro') as tmp:
            tmp.write(old_src)
            tmp.flush()
            old = subprocess.run(['xacro', tmp.name, 'closed:=' + closed], capture_output=True, text=True,
                                 check=True).stdout
        new = layout.compose_sdf(lay, closed=closed)
        problems, n = compare(old, new)
        print('closed:=%s  %d world elements, %d differences' % (closed, n, len(problems)))
        for p in problems:
            print('  ' + p)
        failed |= bool(problems)
        if not re.search(r'<world\b', new):
            failed = True
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
