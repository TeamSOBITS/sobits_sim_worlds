#!/usr/bin/env python3
"""Spawn / move / replace / remove / reset two models in a running simulator through SceneClient (ADR 0002) and
print a PASS / FAIL table; exits non-zero on a failure.

  python3 scripts/scene_demo.py --sim gz --at -5 1.5        # Gazebo: world.launch.py (gzserver)
  python3 scripts/scene_demo.py --sim isaac --at -5 1.5     # Isaac Sim with simulation_interfaces (isaac_sim.sh)
  python3 scripts/scene_demo.py --sim mujoco --at 1.1 -1.0   # sim_world.launch.py simulator:=mujoco (mujoco_sim_server);
      in rcw2026_arena 1.1 -1.0 is clear of walls (from -5 1.5 the x + 0.6 move ends in one)

Positions are compared in x / y only (objects settle under gravity); --tol in metres.
"""
import argparse
import math
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.sim_control import profiles  # noqa: E402
from sobits_sim_worlds.sim_control.scene_client import SceneClient  # noqa: E402


def near(pose, x, y, tol):
    return pose is not None and math.hypot(pose[0] - x, pose[1] - y) <= tol


def gone(client, name, tol):
    """Out of the scene: not listed, or parked off the arena."""
    names = client.entities()
    if names is not None and name not in names:
        return True
    pose = client.get_pose(name)
    return pose is None or pose[0] >= profiles.PARK_X - tol


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', default=profiles.AUTO, choices=[profiles.AUTO] + sorted(profiles.PROFILES))
    ap.add_argument('--prefix', help='service namespace (default: the profile\'s)')
    ap.add_argument('--asset-root', help='export/ root (Isaac: USD models)')
    ap.add_argument('--at', nargs=2, type=float, default=(0.0, 0.0), metavar=('X', 'Y'),
                    help='free floor spot; the demo uses it and 0.6 m beside it')
    ap.add_argument('--z', type=float, default=0.05)
    ap.add_argument('--models', nargs=2, default=('trash_box', 'rcw26_cushion'), metavar=('A', 'B'),
                    help='two models with one free rigid body each (bag_black tumbles in Isaac Sim)')
    ap.add_argument('--tol', type=float, default=0.1)
    ap.add_argument('--settle', type=float, default=1.0, help='seconds between a change and its check')
    args = ap.parse_args(argv)

    rclpy.init()
    node = rclpy.create_node('scene_demo')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    client = SceneClient(node, args.sim, asset_root=args.asset_root, prefix=args.prefix,
                         callback_group=ReentrantCallbackGroup())
    (x, y), z, tol = args.at, args.z, args.tol
    a, b = ('demo_' + m for m in args.models)
    uri_a, uri_b = ('model://' + m for m in args.models)
    rows = []

    def check(step, ok, detail=''):
        rows.append((step, bool(ok), detail))
        print('%s  %-28s %s' % ('PASS' if ok else 'FAIL', step, detail), flush=True)

    def settle():
        time.sleep(args.settle)

    try:
        before = client.entities()
        check('get_entities', before is not None, '%d entities' % len(before or []))
        for n in (a, b):  # a previous run may have left them
            client.remove(n)
        check('spawn A', client.spawn(a, uri_a, (x, y, z)))
        settle()
        pose = client.get_pose(a)
        check('A at the spawn pose', near(pose, x, y, tol), pose and '(%.2f, %.2f, %.2f)' % pose[:3])
        check('spawn A again (teleports)', client.spawn(a, uri_a, (x + 0.6, y, z)))
        settle()
        pose = client.get_pose(a)
        check('A teleported', near(pose, x + 0.6, y, tol), pose and '(%.2f, %.2f, %.2f)' % pose[:3])
        check('set_pose A', client.set_pose(a, (x, y + 0.6, z, 0.0, 0.0, 0.7071068, 0.7071068)))
        settle()
        check('A moved', near(client.get_pose(a), x, y + 0.6, tol))
        check('replace: remove A', client.remove(a))
        check('replace: spawn B at A', client.spawn(b, uri_b, (x, y + 0.6, z)))
        settle()
        pose_b, pose_a = client.get_pose(b), client.get_pose(a)
        check('B there, A gone', near(pose_b, x, y + 0.6, tol) and gone(client, a, tol),
              'B %s, A %s' % tuple(p and '(%.2f, %.2f, %.2f)' % p[:3] for p in (pose_b, pose_a)))
        check('remove B', client.remove(b))
        settle()
        check('B gone', gone(client, b, tol))
        check('spawn A after remove', client.spawn(a, uri_a, (x, y, z)))
        settle()
        check('A back', near(client.get_pose(a), x, y, tol))
        check('reset_simulation', client.reset())
        settle()
        after = client.entities()
        check('entities after reset', after is not None, 'A listed: %s' % (a in (after or [])))
    finally:
        failed = [r for r in rows if not r[1]]
        print('%d/%d passed (%s)' % (len(rows) - len(failed), len(rows), client.sim))
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
