# World-reset baseline

A baseline file is every remove / teleport call of 20 seeded resets (seed 0, set once before the first reset) of one
task, written by `record_reset_baseline.py` as `<task>.json`. The randomizer (`randomization.resetter`) must keep
reproducing every recorded file exactly:

```bash
python3 test/reset_baseline/record_reset_baseline.py --check --out <baseline dir> --tasks <task>...
```

The recorded tasks are the VLA tasks, which live in sobits_vla_tools `sobits_vla_common/config/tasks/`; their
baselines are in `sobits_vla_common/test/reset_baseline/` and its `test/test_yubi_tasks.py` replays them.

History:

- M0: recorded from `sobits_vla_common.world_reset.WorldResetter` (sobits_vla_tools 99d4070), one file per
  `world_reset_*.yaml`, every preset of a file reset in sequence from one seed; M3 (ADR 0003) replayed them
  against `config/tasks/` and `randomization.resetter`.
- 2026-12-08: recorded again after the objects moved from the world layouts into the tasks (pear, bowl and
  box_to_pick got a `uri`; the new preset `can_on_table`), every pose and every other call unchanged.
- 2026-12-08 (one task per file, ADR 0003 amendment): the preset files were split into one file per task and the
  baselines re-keyed by task. Before the change, every preset was recorded alone (`random.seed(0)` right before
  it); each new task baseline equals the record of its old preset, except the `remove` calls of models that only
  other presets of the same file had (a resetter shared by all presets removed them). `data/` is gone: the one
  file it held (`world_reset_sobit_home.json`) became the `sobit_home_*` baselines in sobits_vla_common.
