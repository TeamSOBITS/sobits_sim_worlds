#!/usr/bin/env python3
"""Write a task with random objects on the furniture of a world (command line of sobits_sim_worlds.worldgen.placement):

  generate_random_task.py --world rcjo2025_arena --output config/tasks/rcjo2025_random_1.yaml --seed 3
  generate_random_task.py --task rcjo2025_arena_random --object-count 10 --output /tmp/objects.yaml
  ros2 launch sobits_sim_worlds world.launch.py world:=rcjo2025_arena task:=rcjo2025_random_1

The random: block of --task (default: <world>_random of config/tasks when it exists, else every surface of the
world's furniture) is drawn once; the task written holds the objects, each standing on a surface (on_surface)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.worldgen.placement import main  # noqa: E402

if __name__ == '__main__':
    sys.exit(main())
