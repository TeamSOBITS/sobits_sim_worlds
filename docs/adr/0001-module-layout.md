# ADR 0001: module layout of the sobits_sim_worlds Python package

Status: proposed (2026-12-06), project `sim-worlds` milestone M1

## Context

sobits_sim_worlds is one ROS 2 package (ament_cmake + `ament_python_install_package`) whose Python package is a
flat list of 13 modules, plus 27 scripts. The redesign adds a simulation_interfaces control layer (M2), the scene /
randomization code moved from sobits_vla_tools (M3) and asset importers (M4, M5). Decisions already taken: stay one
ROS package (D2), move code without compatibility re-exports and update consumers on branches (D8).

Who imports what today (2026-12-06):

| module | users outside this package |
|---|---|
| `sim_launch` | sobit_home, sobit_light, sobit_pro bringups (`robot.launch.py`, `sim_minimal`, `include/*`, `robot_arguments.py`) |
| `launch_utils` | one TDP figure script (`docs/2027_RoboCup_TDP/scripts/dr/render_dr_gz.sh`) |
| all others | only this package's scripts, launch files and modules |

## Decision

1. The ROS package, its name, launch files, installed executables and script names stay as they are. Script CLIs do
   not change (README and other repos call them).
2. `sobits_sim_worlds.sim_launch` and `sobits_sim_worlds.launch_utils` stay top-level: they are the public API of the
   robot bringups. No other repo needs a change in M1.
3. Everything else moves into subpackages by concern:

```
sobits_sim_worlds/
  __init__.py
  sim_launch.py            public, unchanged (robot bringups)
  launch_utils.py          public, unchanged
  assets/                  where models and exported files are
    layout.py              <- sim_assets.py     export/ and HF dataset layout, PKG, repo ids
    registry.py            <- model_assets.py   config/model_assets.yaml (provenance, licence, visibility)
    sdf_models.py          <- sdf_models.py     model roots, model:// and Fuel resolution, world includes
    fuel.py                <- fuel_models.py    Gazebo Fuel cache and localized copies
  worldgen/                worlds generated before launch
    placement.py           <- generate_worlds.py          random YCB placement on surfaces
    humans.py              <- human_spawn_utils.py        gz_human_sim placement
    runtime.py             <- random_world_runtime_lib.py runtime regeneration helpers
  sim_control/             runtime scene control
    gz_cli.py              <- gz_models.py      gz CLI pose / spawn / remove (kept until M2 replaces its users)
  mujoco/
    scene.py               <- mujoco_scene.py   MJCF world + robot merge (removed 2026-12-11, ADR 0002 amendment)
  export/
    usd_postprocess.py     <- postprocess_usd.py
```

   M2 adds `sim_control/` (simulation_interfaces client) and `mujoco/sim_interfaces_server.py` (from
   `export/_staging_mujoco/sim_shim.py`); M3 adds `randomization/` and `config/scenes/`; M4 / M5 add `importers/`.
4. Path anchors are kept exact: `assets/layout.py` computes `PKG` one directory higher than `sim_assets.py` did, so
   `config/`, `models/`, `export/` resolve to the same places (checked by a test).
5. Scripts stay thin: they import from the new locations; no logic moves out of scripts in M1 (extracting
   `export_sim_formats` / `validate_*` logic into `export/` is left for when CI needs it, M7).
6. Tests: `test/` gets pytest coverage for the moved modules (import of every module, `PKG` anchors, `model://`
   resolution, registry checks), runnable without a simulator.

## M1 work items (one commit each)

1. this ADR
2. `assets/` (layout, registry, sdf_models, fuel) + importers updated
3. `worldgen/` (placement, humans, runtime) + importers updated
4. `sim_control/gz_cli.py`, `mujoco/scene.py`, `export/usd_postprocess.py` + importers updated
5. tests for the moved modules
6. retire `src/sobits_gazebo_worlds`: replace hard-coded `sobits_gazebo_worlds` paths in this repo (README), in
   sobits_vla_tools (22 files: world_reset / task configs) and sobits_isaaclab (4 files), each on its own branch
   created with `git worktree` so the current working trees (uncommitted WIP) are not touched
7. re-export `export/` (SDF / USD / MJCF, with the MJCF `gap` fix from the AR task) so no exported file names the old
   package

## Needs the user's decision before step 6 / 7

- The two untracked `worlds/rc*2026_data_collection.world.xacro` use `$(find sobits_gazebo_worlds)` (1 and 3
  places). Edit them in place to `$(find sobits_sim_worlds)` (they stay untracked; backup in
  `~/backups/sobits_sim_worlds/2026-12-06_m0/`)?
- Deleting the shim directory `src/sobits_gazebo_worlds` (symlinks + COLCON_IGNORE, not a git repo) once nothing
  uses it.
- Re-publishing the re-exported files to HF `team-sobits/sobits_sim_assets` at the end of M1.

## Consequences

- No change for the robot bringups; internal imports change once.
- The package layout gives M2–M5 a fixed place for their code.
- Out-of-tree users of internal modules (none found) would break; D8 accepts that.
