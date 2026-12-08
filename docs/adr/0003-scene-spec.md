# ADR 0003: one scene spec, and the reset randomizer as a library

Status: accepted (2026-12-07), project `sim-worlds` milestone M3

## Context

Two scene descriptions exist today:

- `sobits_vla_tools/sobits_vla_common/config/world_reset_*.yaml` (7 files): ROS parameter files of `world_reset_node`.
  Besides the robot part (joint reset pose, wheel straightening, topics) they hold the scene: presets, each with
  `models` / `pool` / `pool_count`, every model with `pose`, `randomize` [lo, hi] offsets, a clearance `radius` and an
  optional `uri`. Parameters are flat (`world_reset.<preset>.<model>.pose.x`) because ROS parameters cannot hold a
  list of dicts. `WorldResetter` (`sobits_vla_common/world_reset.py`) samples a preset; `deploy_node` parses the same
  YAML for its lift / fall baselines.
- `config/placement/*.yaml` here: `placement_areas` (furniture surfaces) for `worldgen.placement`, the random YCB
  layout written into a world before launch (`generate_worlds.py`, `random_world.launch.py`).

`world_reset_node` does two jobs: the robot side (joint trajectories to a reset pose, wheel straightening,
`sobits_interfaces/VlaResetWorld`, vla parameter schema) and the scene (sample a preset, place it through
`SceneClient`, ADR 0002).

## Decision (user, 2026-12-07)

1. **Library only.** This package gets the scene side as a library; `world_reset_node` stays in `sobits_vla_common`
   with the robot side and the service, and calls the library in-process. No new node, no service hop, no
   `sobits_interfaces` dependency here.
2. **New scene files, no old-format fallback.** A scene is a plain YAML file in `config/scenes/<name>.yaml`:

   ```yaml
   world: rcw2026_arena            # Gazebo world name (informational for other simulators)
   active_preset: pickup_block     # preset of a reset that names none (else 'default')
   presets:
     pickup_block:
       models:                     # placed every reset, in this order
         sobit_home: {pose: {x: -3.5, y: 4.35, z: 0.0, yaw: 1.5708}}
         pear:
           uri: model://ycb_016_pear   # spawned on first use, removed when another preset runs
           radius: 0.0499              # clearance for overlap rejection (0 = never blocks; optional: else the uri's one in config/object_catalog.yaml)
           pose: {x: -3.0, y: 4.35, z: 0.7337}          # x, y, z required; roll / pitch / yaw default 0
           randomize: {x: [-0.05, 0.05], yaw: [-3.1416, 3.1416]}   # uniform offsets per reset
       pool: {apple: {...}, pear: {...}}   # candidates, same blocks as models
       pool_count: [3, 4]                  # [lo, hi] drawn from pool per reset
       reference: {sobit_home: {pose: {...}}}   # pose known, never placed (deploy_node's lift / fall baseline)
   placement_areas: [...]          # optional: worldgen.placement surfaces (config/placement moves here)
   ```

   `world_reset_*.yaml` keeps the robot part and names its scene with `world_reset.scene: <name | path>`
   (a name is looked up in this package's `config/scenes/`). The 7 configs are converted with their comments, and
   `config/placement/*.yaml` moved to `config/scenes/` unchanged (`placement_areas` was already its only key).
   A relative `uri` (`_staging_cup_plate/cup.usda`) is resolved against the asset root (`SOBITS_SIM_ASSET_ROOT` or
   `export/`), so scene files carry no machine paths.

## Modules

```text
sobits_sim_worlds/
  scene/spec.py            load(name | path) -> Scene: world, active_preset, presets (resetter dicts), placement_areas;
                           model_pose(preset, model) for baselines; no ROS imports
  randomization/resetter.py  WorldResetter, ResetResult (from sobits_vla_common.world_reset, behaviour unchanged)
  randomization/scene_reset.py  SceneResetter: WorldResetter placing through SceneClient (spawn a uri model once,
                           teleport afterwards, remove = delete or park)
```

## Amendment: objects on a furniture surface (user, 2026-12-08)

- A model may carry `on_surface: {model: <furniture>, surface: <name, default top>}`. Its `pose` and `randomize`
  are then relative to the centre of that surface of `config/model_surfaces.yaml` (x / y along the furniture's
  axes, z above it, yaw added to the furniture's); the furniture is taken as upright.
- The frame is resolved when the object is placed: a launch with `task:=` uses the layout's furniture pose, a reset
  the simulator's pose of the furniture (the layout's when the simulator does not know that name), once per reset.
  The pose is turned into a world pose before the overlap check; the random draws are the same as for a world pose.
- Furniture missing from the world fails that model only. `on:` is refused (YAML reads it as `true`).
- Measured (2026-12-08): a static furniture model moved at runtime keeps colliding at its new place in Gazebo
  (set_entity_state), Isaac Sim (set_entity_state) and MuJoCo (`model.body_pos`; not exposed by the MuJoCo server,
  which only moves free bodies).

## Consequences

- Equivalence: the moved `WorldResetter` on the converted scene files must reproduce `test/reset_baseline/data`
  (20 seeded resets per preset, recorded from sobits_vla_tools 99d4070) call for call; a test checks it.
- `sobits_vla_tools` (branch, option A of the plan): `world_reset_node` reads `world_reset.scene`, `world_reset.py`
  and its test move here, `deploy_node` reads baselines through `scene.spec`. Running evals pin their own checkouts.
- Placement areas and presets share a file format but stay separate samplers; merging them (presets that draw from
  areas) is left for when a task needs it.

## Amendment: tasks and world placement areas (user, 2026-12-08)

- `config/scenes/` is `config/tasks/`: a task is an experiment in a world (the objects placed and re-drawn per reset).
  The code keeps the `scene` names (`scene.spec`, `world_reset.scene`). A task name may be `<package>/<name>`, that
  ROS package's `share/<package>/config/tasks/<name>.yaml`.
- Placement areas belong to the world, not to a task: they are a key of the world layout (`config/worlds/<w>.yaml`,
  ADR 0006). `random_world.launch.py` takes the base world's by default; task files no longer hold them.
- The six YUBI tasks (simulator-specific assets: `usd/models/...`, `_staging_*`) and their reset baselines moved to
  sobits_vla_tools (`sobits_vla_common/config/tasks/`), which names them `sobits_vla_common/<task>`. The tasks here
  use only simulator-independent uris (`model://`, `simready://`, `toxsam://`).

## Amendment: random objects are a task's random: block (user, 2026-12-08)

Supersedes "Placement areas belong to the world" above and resolves the consequence "merging them (presets that draw
from areas) is left for when a task needs it".

- A world holds furniture only; a task holds everything an experiment places or varies: objects, people,
  randomization. Worlds and tasks stay separate files; a task names its world with `world:`.
- A preset may have `random: {count, seed, prefix, categories, edge_margin, gap, max_height, surfaces: [{model,
  surface, edge_margin, gap, categories, weight, max_objects}]}` (`worldgen/placement.py`). `count` is an int or
  `[lo, hi]`; defaults: 15 objects, prefix `random`, edge margin 0.05 m, gap 0.01 m. Without `surfaces`, every surface
  of every model of the world is used, except models marked `objects: false` in `config/model_surfaces.yaml` (chairs,
  sofas, beds, the trash box: a task may still name them) and surfaces higher than `max_height` (1.6 m above the
  floor). Unknown keys or categories, a model the world lacks or a surface the model lacks are errors
  (`check_model_assets.py` checks every task on a layout, its `on_surface` models too).
- `placement.expand` turns the block into task models `{name, uri, on_surface: {model, surface}, pose}`, the pose
  local to the surface centre (`geometry.to_frame`, the inverse of `in_frame`), with the rules of the random worlds
  (fit by bounding box and clearance, centre inset by max(edge margin, radius), radius + radius + gap, a full surface
  hands over, 5 mm drop above the surface minus the catalogue `bottom`). The preset's fixed models are obstacles.
- A launch with `task:=` draws the block once (its seed, else anew) and composes the objects like other task models.
  `SceneResetter.reset` draws a new set per reset (the same set with a seed) on the furniture where the simulator has
  it, removes the previous random objects that are not drawn again (and respawns a name drawn with another uri), and
  hands the set to `WorldResetter` as extra models without `randomize`, so presets without `random:` draw exactly
  as before (the recorded baselines are unchanged).
- A task model may be `static: true` (the people of a GPSR task): a launch composes it static; a reset spawns it
  static in Gazebo (an SDF with `<static>`, model:// uris), as its asset is in Isaac Sim and MuJoCo (the MuJoCo pool
  bodies are free bodies).
- The placement areas of pnp_challenge, precomp2025_arena and rcjo2025_arena moved to
  `config/tasks/<world>_random.yaml` (count 15; keys renamed: `name` -> `model`, `surface_name` -> `surface`,
  `allowed_categories` -> `categories`, `selection_weight` -> `weight`).

## Amendment: one task per file, one reset node (user, 2026-12-08)

Supersedes the `active_preset` / `presets:` format of the decision above, item 1 ("`world_reset_node` stays in
`sobits_vla_common`") and the "behaviour unchanged" baselines per preset; the sections above stay as history.

- A task file is one task. Its top-level keys are `world`, `models`, `pool`, `pool_count`, `random` and `reference`;
  `presets:` / `active_preset:` are an error that says to split the file into one file per task. There is no
  `<task>:<preset>` form any more: `task:=`, `world_task:=` and `world_reset.task` take a name, `<package>/<task>` or
  a path. `Scene` (`scene/spec.py`) is the task: `model_pose(model)`, `random_models(...)`, `resetter_scene()`.
- sobits_sim_worlds' `sobit_home.yaml` was split into sobits_vla_common `config/tasks/` (one file per former preset:
  `sobit_home_pear_bowl` (was `default`), `sobit_home_can_on_shelf`, `sobit_home_can_on_shelf_jitter`,
  `sobit_home_can_on_table`, `sobit_home_pickup_block`, `sobit_home_sort_seen`, `sobit_home_sort_unseen`), each with
  the world its objects stand in; `sobit_home_gz_yubi_pear` into `sobit_home_gz_yubi_pear`, `_pear_fixed` and
  `_oranges`. This package keeps the `*_objects`, `*_random`, `simready_demo` and `toxsam_demo` tasks.
- A reset places the task's models only: the models of the other presets of a file are no longer removed at a reset
  (they are other tasks now). The recorded baselines (`test/reset_baseline/<task>.json`, sobits_vla_common) are the
  old preset recordings, seed 0, minus those removes.
- One reset node: `world_reset_node.py` (logic in `randomization/world_reset_node.py`, no sobits_vla_* import),
  node `world_reset_node`, parameters `world_reset.*` (`world_reset.task`; `world_reset.scene` and
  `world_reset.active_preset` are gone, no aliases). It serves `~/reset_simulation`
  (`simulation_interfaces/srv/ResetSimulation`): `SCOPE_DEFAULT`, `SCOPE_ALL` or any scope with `SCOPE_STATE` reset
  the robot (optional robot part: reset pose, wheel straightening, wait until still) and place the task;
  `SCOPE_SPAWNED` alone removes the task's objects (`SceneResetter.clear`); `SCOPE_TIME` alone is
  `RESULT_FEATURE_UNSUPPORTED`. The reply is `RESULT_OK` / `RESULT_OPERATION_FAILED` with the old message in
  `error_message`; the names of the placed or removed models (the old `models_reset`) are logged by the node. It
  replaces sobits_vla_common's `world_reset_node` (`sobits_interfaces/VlaResetWorld`, `~/reset_world`) and
  `random_world_manager.py` (`/random_world/regenerate`, `/random_world/clear`, `/sobits_sim_worlds/change_world`).
- `random_world.launch.py` starts Gazebo with the drawn task as before and the reset node on the random task, with
  `object_count` / `seed` written into the task it resets.
