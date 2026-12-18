#!/usr/bin/env python3
"""Record what a seeded run of WorldResetter does for a task (no ROS, no simulator).

Each task is reset N times from one seed (random.seed right before its first reset); each remove / teleport call is
written to <out>/<task>.json: {task, seed, resets, runs: [{success, placed, calls}]}. A recorded file is the baseline
the randomizer must keep reproducing exactly (sobits_vla_common test/reset_baseline holds the VLA tasks' ones).

usage: record_reset_baseline.py --tasks <task or task file>... [--out DIR] [--seed 0] [--resets 20] [--check]
       (--check: compare with the files in --out instead of writing)
"""
import argparse
import json
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.randomization.resetter import WorldResetter  # noqa: E402
from sobits_sim_worlds.scene import spec  # noqa: E402


def record(scene, seed, resets, resetter_cls=WorldResetter, frame_fn=None):
    """Every set_pose / remove call of `resets` resets of a scene dict (Scene.resetter_scene()), seeded once;
    frame_fn places on_surface models (Scene.frame: the furniture at its layout pose)."""
    calls = []

    def set_pose(name, *pose):
        calls.append(['set_pose', name] + [round(v, 9) for v in pose])
        return True

    def remove(name):
        calls.append(['remove', name])
        return True

    random.seed(seed)
    kw = {'frame_fn': frame_fn} if frame_fn else {}
    resetter = resetter_cls(scene, set_pose, remove_fn=remove, **kw)
    runs = []
    for _ in range(resets):
        calls.clear()
        result = resetter.reset()
        runs.append({'success': result.success, 'placed': result.models_placed, 'calls': list(calls)})
    return runs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--tasks', nargs='+', required=True, help='task names, <package>/<task> or task files')
    ap.add_argument('--out', default=str(Path(__file__).resolve().parent / 'data'))
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--resets', type=int, default=20)
    ap.add_argument('--check', action='store_true')
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    failed = 0
    for task in args.tasks:
        scene = spec.load(task)
        doc = {'task': scene.name, 'seed': args.seed, 'resets': args.resets,
               'runs': record(scene.resetter_scene(), args.seed, args.resets, frame_fn=scene.frame)}
        target = out_dir / (scene.name + '.json')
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
