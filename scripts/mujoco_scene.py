#!/usr/bin/env python3
"""Write a MuJoCo scene = exported world + exported robot at a pose, for mujoco_ros2_control (`mujoco_model`). (command line of sobits_sim_worlds.mujoco.scene)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.mujoco.scene import main  # noqa: E402

if __name__ == '__main__':
    sys.exit(main())
