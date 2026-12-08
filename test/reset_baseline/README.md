# World-reset baseline

`data/<config>.json`: every remove / teleport call of 20 seeded resets (seed 0) per preset of each
`world_reset_*.yaml`, recorded from `sobits_vla_common.world_reset.WorldResetter` in sobits_vla_tools 99d4070
before the randomizer moves into this package. The moved code must reproduce these files exactly:

```bash
python3 test/reset_baseline/record_reset_baseline.py --check \
  --resetter <module with WorldResetter> --pythonpath <its root> --configs <world_reset_*.yaml>
```

Since M3 (ADR 0003) the scenes live in `config/tasks/` and the randomizer in `randomization.resetter`;
`test/test_scene_baseline.py` replays every baseline file against them (no flags needed):

```bash
python3 -m pytest test/test_scene_baseline.py
```

2026-12-08: `world_reset_sobit_home.json` was recorded again from `randomization.resetter` after the objects moved
from the world layouts into the tasks (pear, bowl and box_to_pick got a `uri`, so a preset without them now removes
them; the new preset `can_on_table`). Checked before recording: every pose and every other call of the old presets
is unchanged.
