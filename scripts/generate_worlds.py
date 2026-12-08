#!/usr/bin/env python3
"""Write a world layout: a base world plus random objects (command line of sobits_sim_worlds.worldgen.placement)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.worldgen.placement import main  # noqa: E402

if __name__ == '__main__':
    sys.exit(main())
