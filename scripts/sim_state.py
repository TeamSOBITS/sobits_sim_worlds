#!/usr/bin/env python3
"""Pause or play a running simulator through simulation_interfaces (SceneClient.set_paused); waits for the service.

  sim_state.py pause [--sim gz] [--wait 60]       # world.launch.py paused:=true runs this
  sim_state.py play --sim isaac
  sim_state.py wait --sim gz                      # returns once the simulator answers (world.launch.py's /clock)
"""
import argparse
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from simulation_interfaces.srv import SetSimulationState

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.sim_control import profiles  # noqa: E402
from sobits_sim_worlds.sim_control.scene_client import SceneClient  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('state', choices=('pause', 'play', 'wait'))
    ap.add_argument('--sim', default=profiles.AUTO, choices=[profiles.AUTO] + sorted(profiles.PROFILES))
    ap.add_argument('--prefix', help="service namespace (default: the profile's)")
    ap.add_argument('--wait', type=float, default=60.0, help='seconds to wait for the simulator')
    args, ros_args = ap.parse_known_args(argv)
    rclpy.init(args=ros_args)
    node = rclpy.create_node('sim_state')
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    client = SceneClient(node, args.sim, prefix=args.prefix, callback_group=ReentrantCallbackGroup())
    deadline = time.monotonic() + args.wait
    ok = False
    try:
        service = node.create_client(SetSimulationState, client.profile.service('set_simulation_state'))
        while not service.wait_for_service(timeout_sec=1.0) and time.monotonic() < deadline:
            pass  # the simulator is still starting (world.launch.py runs this beside gzserver)
        ok = args.state == 'wait' and service.service_is_ready()
        while args.state != 'wait' and not ok and time.monotonic() < deadline:
            ok = client.set_paused(args.state == 'pause')
            if not ok:
                time.sleep(1.0)
        print('%s: %s' % (args.state, 'ok' if ok else 'failed after %.0f s' % args.wait), flush=True)
    finally:
        executor.shutdown()
        spinner.join(timeout=5.0)  # a thread still spinning at exit aborts the process
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
