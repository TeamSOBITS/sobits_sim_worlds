#!/usr/bin/env python3
"""The world reset node (sobits_sim_worlds.randomization.world_reset_node): ~/reset_simulation
(simulation_interfaces/srv/ResetSimulation) re-draws and places the task named by world_reset.task, with the robot's
reset pose when one is configured; SCOPE_SPAWNED removes the task's objects.

  ros2 run sobits_sim_worlds world_reset_node.py --ros-args -p world_reset.task:=rcjo2025_arena_random -p use_sim_time:=true
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.randomization.world_reset_node import main  # noqa: E402

if __name__ == '__main__':
    main()
