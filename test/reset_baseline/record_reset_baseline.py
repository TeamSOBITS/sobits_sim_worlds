#!/usr/bin/env python3
"""Record what a seeded run of WorldResetter does for each world_reset_*.yaml (no ROS, no simulator).

The scene dict is built from the YAML the way world_reset_node._load_scene builds it from parameters, then every
preset is reset N times from one seed; each remove / teleport call is written to <out>/<config>.json. The files
from sobits_vla_common (before the move) are the baseline the moved randomizer must reproduce exactly.

usage: record_reset_baseline.py --resetter sobits_vla_common.world_reset --pythonpath <dir> --configs <yaml>...
       [--out DIR] [--seed 0] [--resets 20] [--check]   (--check: compare with the files in --out instead of writing)
"""
import argparse
import importlib
import json
import random
import sys
from pathlib import Path

import yaml

POSE_KEYS = ('x', 'y', 'z')
RPY_KEYS = ('roll', 'pitch', 'yaw')
FIELDS = POSE_KEYS + RPY_KEYS


def load_models(block, names):
    """world_reset_node._load_models: skip a model without x/y/z; randomize needs 2 values."""
    models = []
    for name in names or []:
        spec = block.get(name) or {}
        pose = spec.get('pose') or {}
        if any(k not in pose for k in POSE_KEYS):
            continue
        entry = {'name': name, 'pose': {k: float(pose.get(k, 0.0)) for k in FIELDS}}
        randomize = {k: list(v) for k, v in (spec.get('randomize') or {}).items()
                     if k in FIELDS and len(v) == 2}
        if randomize:
            entry['randomize'] = randomize
        entry['radius'] = float(spec.get('radius', 0.0))
        if spec.get('uri'):
            entry['uri'] = str(spec['uri'])
        models.append(entry)
    return models


def load_scene(path):
    """world_reset_node._load_scene for a parameter YAML."""
    doc = yaml.safe_load(Path(path).read_text())
    params = next(iter(doc.values()))['ros__parameters']['world_reset']
    scene = {'presets': {}, 'active_preset': str(params.get('active_preset') or '')}
    for preset in params.get('presets') or []:
        block = params.get(preset) or {}
        data = {'models': load_models(block, block.get('models')),
                'pool': load_models(block, block.get('pool'))}
        if block.get('pool_count'):
            data['pool_count'] = list(block['pool_count'])
        scene['presets'][preset] = data
    return scene


def record(resetter_cls, scene, seed, resets):
    calls = []

    def set_pose(name, *pose):
        calls.append(['set_pose', name] + [round(v, 9) for v in pose])
        return True

    def remove(name):
        calls.append(['remove', name])
        return True

    random.seed(seed)
    out = {}
    resetter = resetter_cls(scene, set_pose, remove_fn=remove)
    for preset in scene['presets']:
        runs = []
        for _ in range(resets):
            calls.clear()
            result = resetter.reset(preset)
            runs.append({'success': result.success, 'placed': result.models_placed, 'calls': list(calls)})
        out[preset] = runs
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--resetter', default='sobits_vla_common.world_reset',
                    help='module that defines WorldResetter')
    ap.add_argument('--pythonpath', action='append', default=[], help='directory to put on sys.path')
    ap.add_argument('--configs', nargs='+', required=True)
    ap.add_argument('--out', default=str(Path(__file__).resolve().parent / 'data'))
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--resets', type=int, default=20)
    ap.add_argument('--check', action='store_true')
    args = ap.parse_args()
    sys.path[:0] = args.pythonpath
    resetter_cls = importlib.import_module(args.resetter).WorldResetter

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    failed = 0
    for cfg in sorted(args.configs):
        doc = {'config': Path(cfg).name, 'seed': args.seed, 'resets': args.resets,
               'presets': record(resetter_cls, load_scene(cfg), args.seed, args.resets)}
        target = out_dir / (Path(cfg).stem + '.json')
        if args.check:
            same = target.exists() and json.loads(target.read_text()) == doc
            failed += not same
            print(('OK    ' if same else 'DIFF  ') + target.name)
        else:
            target.write_text(json.dumps(doc, indent=1) + '\n')
            print('wrote ' + target.name)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
