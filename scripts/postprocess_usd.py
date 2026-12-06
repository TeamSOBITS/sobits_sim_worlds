#!/usr/bin/env python3
"""Author Isaac Sim (PhysX) settings the SDF converter cannot express. (command line of sobits_sim_worlds.export.usd_postprocess)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.export.usd_postprocess import main  # noqa: E402

if __name__ == '__main__':
    sys.exit(main())
