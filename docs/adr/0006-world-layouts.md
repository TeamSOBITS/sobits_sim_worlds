# ADR 0006: Worlds as a shell plus a YAML layout

Status: accepted (2026-12-08), project `sim-worlds` milestone M6. Decisions 1-3 by the user, 2026-12-07; the full
world xacros were removed once every world was converted and checked (2026-12-08).

## Context

Each world is one xacro (`worlds/<world>.world.xacro`) that holds the building (walls, door frames, floor
planes, doors, lights, physics, plugins) and every piece of furniture as an `<include>`. Variants of the same
building are copies: `rcw2026_arena_can` and `rcw2026_arena_closed_can` (local MJCFs with one more object),
`rcw2026_data_collection` (the arena with other furniture). The export turns each world into one SDF, one USD
(50 MB for rcw2026_arena: every model's meshes inlined) and one MJCF, and these full worlds are on Hugging Face.

Runtime objects already come from YAML (`config/scenes/*.yaml`, ADR 0003) and are spawned or teleported through
`SceneClient` (ADR 0002). MuJoCo cannot add bodies at runtime, so its objects are compiled into the scene up front.

## Decision

1. **Shell + layout.** `worlds/shells/<shell>.world.xacro` keeps the building: walls, floor, doors, lights,
   physics, plugins, and anything that depends on xacro arguments (the `closed` ceiling, transoms, room lights).
   `config/worlds/<world>.yaml` lists the models placed in it, as `static` (furniture) and `dynamic` (free bodies
   present at start), with a uri (`model://`, a Fuel URL, `simready://`, `toxsam://`) and a pose in the scene-file format.
   `extends` and `remove` make a variant of another layout. `worldgen/layout.py` loads layouts. Layouts can share a
   shell (`<arena>_infra`); a shell whose world is named after itself gives the composed world the layout's name
   (Gazebo world, USD default prim: referenced, not sublayered, under that name; MJCF model).
2. **Composed at load, not spawned.** The furniture is part of the world each simulator loads; it changes per
   launch, not per reset. Dynamic objects keep being placed per reset by `SceneResetter` (ADR 0003).
   - Gazebo: the expanded shell SDF plus one `<include>` per model (`layout.compose_sdf`).
   - Isaac Sim: a small layer that sublayers the exported shell USD and references each model's exported USD at
     its pose (`worldgen/usd_world.py`). A static model placed from a dynamic model's USD gets its
     RigidBodyAPI / MassAPI deleted and its mesh colliders made triangle meshes (approximation none), as sdf2usd
     exports a static include; a static model placed dynamic gets a rigid body with its SDF link's mass properties
     and convex-decomposition colliders.
   - MuJoCo: the exported shell MJCF plus each model's exported MJCF at its pose, fixed bodies for static models
     and free bodies for dynamic ones (a static model placed dynamic gets a free joint); names prefixed
     `<entity>/`, assets shared per model (`mujoco/world.py`). A model's own top-level `<pose>`, which sdf2mjcf bakes
     in, is replaced by the layout pose, as an SDF include does.
   - The launches compose: `world.launch.py` (Gazebo) and `sim_launch.world_asset` (MuJoCo, Isaac: from the asset
     root's `<fmt>/shells/` and `<fmt>/models/`, `worldgen/compose.py`), so a layout edit needs no re-export.
     `export_sim_formats.py` writes the shells, the models the layouts place, and the composed worlds where full
     worlds were. A layout's own `closed:` wins over the launch's `world_closed`.
3. **Hugging Face holds shells, models and layouts.** The datasets hold the exported shells (SDF, USD, MJCF), the
   models (as today) and the layout YAMLs (`layouts/<world>.yaml`, flat: `extends` resolved); no composed worlds.
   `publish_sim_assets.py` uploads a tracked, published layout with its shells (both `closed` variants, the USD
   textures they use) and the USD / MJCF of every model it places, including models of other packages (aws, WRC,
   YCB: `source: package` registry entries, credited in `models_attribution.md`); it refuses a layout that places a
   private model. `download_sim_assets.py` fetches the layouts, then their shells and models, and composes the
   worlds (SDF from the exported shell, no xacro needed), so local users keep the same `export/` paths.
   `rcw2026_hri` and `restaurant` are not published; the data-collection worlds stay off Hugging Face for now.
4. **Migration is checked, not copied by hand.** `scripts/split_world.py` splits a world xacro (top-level
   `model://` includes become layout models; ground planes, doors, includes inside xacro blocks or with xacro
   expressions stay in the shell). The composed worlds are compared with the old exports for every world and both
   `closed` values: `compare_world_layout.py` (SDF elements), `compare_world_mjcf.py` (compiled bodies and
   geoms), `compare_world_usd.py` (colliders, rigid bodies, visual meshes, joints, lights). The migration is
   finished and every world is a layout, so these four scripts were removed on 2026-12-08 (they are in the git
   history, last in commit de9d582).

## Findings (rcw2026_arena, 2026-12-07)

- `split_world.py`: 22 static and 3 dynamic models (washing machine, laundry basket, cushion) go to the layout with
  their comments. The four floor planes, the two hinged doors, walls, door frames and the closed-mode ceiling,
  transoms and room lights stay in the shell (544 of 760 lines).
- Gazebo: the composed SDF has the same 47 (open) and 54 (closed) world elements as the old one, poses within
  1e-6 m. A 1 cm move of one chair is reported.
- MuJoCo: the composed MJCF compiles to the same 67 / 74 bodies, 377 / 391 geoms and 188 meshes as the export,
  with the same world poses, masses, contacts and joints. Without sharing assets per model it had 286 meshes
  (four chairs, four copies).
- Isaac Sim: the composed layer (12 KB over a 1.4 MB shell, instead of 50 MB) has the same colliders, rigid
  bodies, visual meshes, joints, lights and physics scene as the export, in world coordinates.
- Across the 11 world xacros, 10 placements use a dynamic model as static furniture (aws SofaB, chair_gray) and
  none the other way round.

## Findings (all worlds, 2026-12-08)

- All 11 world xacros were split; composed, each matches its xacro for both `closed` values in SDF, MJCF and USD.
  Shells keep Fuel models (no `model://` export) and the rcw2026_hri person macro.
- `pick_and_place_challenge` was identical to `pnp_challenge` and was removed (the user kept `pnp_challenge`).
- `rcw2026_arena_can` / `_closed_can` are local layouts (`extends: rcw2026_arena`, kept untracked): the YCB tomato
  can and a free kitchen trash bin. The bin's model is static, 3 kg; the hand-made MJCF had made it 20 kg. The can
  keeps the export's friction clamp (mu 1; its SDF has 2). Settled in MuJoCo, Isaac and Gazebo within 3 mm.
- Composing at launch takes under 0.1 s per world; the composed file is written atomically (parallel launches).
- `precomp2025_arena` and `rcjo2025_arena` had the same shell; they now share `rcjo2025_arena_infra`, and
  rcjo2025's bed, arm chair and apple moved into its layout (the apple's pose made absolute). Composed, both keep
  their names and match the previous worlds (SDF includes, MJCF bodies and geoms, USD physics prims and poses).
- Hugging Face (public): 516 new files (6 layouts, 8 shells x 3 formats, 4 shell textures, 11 external models'
  USD / MJCF), 1740 full-world files pruned (no history rewrite: v0.5.7 and earlier still hold them). A simulated
  download composes all 30 world files identical to the export.

## Amendment: three shared shells (user, 2026-12-08)

- Every layout uses one of three infra shells, so worlds in the same building share its walls, doors and floor and
  every world can be `closed` or not: `rcjo2025_arena_infra` (RCJ 2025 walls and its two entrance doors built
  inline; `worlds/include/rcjo2025_frame.xacro` removed), `rcw2026_arena_infra` (was `rcw2026_arena`) and
  `empty_infra` (floor only: `empty`, `restaurant`). The per-world shells of rcjo2026_arena, rcw2026_hri,
  doing_laundry, pnp_challenge, restaurant and the private data-collection worlds were removed, and so were
  `worlds/empty.world` (now a layout with no models) and `models/pnp_challenge_frame`.
- `worlds/include/world_common.xacro` gives every shell the same gz-sim systems (physics, user commands, scene
  broadcaster, sensors, IMU, contact), 4 ms physics, sun and 20 x 20 m floor.
- Layout keys: `doors:` (`open` / `closed`, or per door `{upper: closed}`; shell xacro args `doors` / `door_<name>`)
  and `args:` (defaults of `${name}` in uris; `world_args` overrides them; a uri resolving to `none` drops the
  model). rcw2026_hri's seats moved from its shell's person macro to `args`.
- pnp_challenge (a 14 x 12.1 m stretch of the RCJ arena) was re-laid out inside the RCJ 2025 frame.
- Fuel models placed by layouts are written `model://fuel_<name>`, the name `config/model_assets.yaml` registers them
  under (its entry holds the uri, `fuel://<owner>/<model>`, short for the fuel.gazebosim.org URL; a layout may also
  write that uri itself). They stay Fuel URLs for Gazebo; the export converts a
  copy from the Fuel cache to USD / MJCF as `fuel_<name>` (registered `source: fuel` with its `uri`, licence from
  the Fuel page) and the composers place it.
- Behaviour changes: doing_laundry (was named doing_laundry_arena) and rcw2026_hri had 2.5 m walls and a ceiling
  always; they now follow `closed:=` (default open). rcw2026_hri lost its scene ambient 1.0; restaurant its ceiling
  and lamp; rcjo2026 and hri gained real door panels; every world steps at 4 ms.

## Amendment: worlds hold furniture, tasks the objects (user, 2026-12-08)

- A layout places furniture only (static, or `dynamic` for furniture that moves: washing machine, laundry basket,
  cushion, trash bin). The objects a robot handles are a task's (`config/tasks`, ADR 0003), each with a `uri`.
- The objects the layouts placed moved to tasks: `precomp2025_arena_objects`, `rcjo2025_arena_objects`,
  `doing_laundry_objects`; pear, bowl, `box_to_pick` and the tomato can of the local data-collection layouts are
  in `sobit_home.yaml` (`default`, `pickup_block`, `can_on_table`) and `sobit_home_gz_yubi_pear.yaml`.
- A world reset spawns a task's objects on first use. A launch that names a task (`world.launch.py task:=`,
  `world_task:=` in the robots' sim launches, `<task>[:<preset>]`) composes the preset's objects into the world, so
  they are there from the start in every simulator (`scene.spec.add_to_world`).
- A test fails when a layout places an object of `config/object_catalog.yaml`.
- Resolved 2026-12-08 (next amendment): random and GPSR objects are tasks, no longer layouts that extend the base
  world.

## Amendment: random and GPSR objects are tasks (user, 2026-12-08)

- A layout has no `placement_areas` any more: where random objects go is the `random:` block of a task (ADR 0003,
  `worldgen/placement.py`); a layout that still has the key is warned about and the key ignored. The areas of
  pnp_challenge, precomp2025_arena and rcjo2025_arena are `config/tasks/<world>_random.yaml`.
- Without a surface list, random objects use every surface of the world's furniture but those of models marked
  `objects: false` in `config/model_surfaces.yaml` (seats, beds, the trash box; policy kept by
  `measure_models.py surfaces --write`) and surfaces above 1.6 m.
- `random_world.launch.py` takes `task:=` (default `<base_world>_random`, else the default surfaces) instead of
  `placement_config:=`, and `save_task:=` / `output_task_name:=` (a task in `config/tasks`) instead of `save_world:=` /
  `output_world_name:=`; it starts Gazebo with `world.launch.py world:=<base_world> task:=<the drawn task>`.
  `scripts/generate_worlds.py` is `scripts/generate_random_task.py`, `scripts/generate_gpsr_world.py` is
  `scripts/generate_gpsr_task.py`; both write tasks (objects with `on_surface`, people `static: true`).

## Amendment: one task per file (user, 2026-12-08)

- A task file is one task (ADR 0003, amendment of the same day): `task:=` and `world_task:=` take a task name,
  `<package>/<task>` or a path; the `<task>[:<preset>]` form above is gone. The objects of `sobit_home.yaml` are the
  sobits_vla_common tasks `sobit_home_pear_bowl`, `sobit_home_pickup_block`, `sobit_home_can_on_table`, ... (one per
  former preset, each naming its world).
- `random_world.launch.py` starts the world reset node (`world_reset_node.py`, `simulation_interfaces/srv/ResetSimulation`)
  instead of `random_world_manager.py`.

## Amendment: no world for a movable bin or a closed room (user, 2026-12-08)

- `rcw2026_arena_can`, `rcw2026_arena_closed_can` and `rcw2026_data_collection` were rcw2026_arena with objects (the
  user): they are no longer worlds. The first two are the sobits_vla_common task `tomato_can_trashbin` on
  `rcw2026_arena` (`world_closed:=true` for the closed room); the tasks of the third name `rcw2026_arena`.
- For that, a task model with the name of a piece of the world's furniture replaces it (`spec.add_to_world`), free to
  move unless `static: true`: the kitchen bin of the tomato task.
- `rcjo2026_data_collection` stays a world: it has less furniture than rcjo2026_arena.

## Amendment: articulated furniture, no loose objects in a world (user, 2026-12-08)

- A static model's joints are frozen in Gazebo (measured: the washing machine's door and tray disappear from the
  moving bodies), so furniture with moving parts cannot be `static`. It is listed under `articulated:` and its model
  anchors its body to the world with a fixed joint from `world` (`washing_machine`, as `rcw26_door` does); the MuJoCo
  composer gives such a model no free joint, the USD keeps its fixed joint.
- The `dynamic:` key is gone (a layout with it is refused). What it held besides the washing machine were loose
  objects: the laundry baskets, the bed cushion and the bag are in the `<world>_objects` tasks
  (`rcjo2026_arena_objects`, `rcw2026_arena_objects`, `rcw2026_hri_objects`, `doing_laundry_objects`), and
  `rcw26_washing_machine` (no joints) is static furniture. The VLA tasks on these worlds start without the basket (the
  user).
- `export_sim_formats.py` also exports the models the tasks of a world place.

## Amendment: a task's objects are spawned, not composed (user, 2026-12-11)

- MuJoCo (mujoco_sim_server) spawns models at run time like Gazebo and Isaac Sim, so a launch that names a task
  (`world.launch.py task:=`, `sim_world.launch.py` / the robots' `world_task:=`) no longer writes a world with the
  task in it (`<world>__<task>` beside the export, a temporary SDF for Gazebo): every simulator loads the furniture-only
  world and `scripts/world_task.py` spawns the task's objects (`spec.world_task`), after the world is loaded (Isaac:
  after the bringup's world reload). Task objects are spawned entities in every simulator.
- A task model named like furniture deletes it first (`SceneClient.delete_world_model`; mujoco_sim_server deletes a
  fixed top-level body as it did free ones). A spawn is free unless static: MuJoCo and Isaac Sim spawn a copy where
  the export says otherwise (`<asset root>/mujoco_spawn/<m>_static.xml`, `usd_spawn/<m>_free.usda` /
  `_static.usda`), Gazebo the model's SDF with `<static>` set.
- Start-up cost: the spawns, measured 0.1 to 5 s per task (trial rows of 2026-12-10_quest_hand_retarget).

## Consequences

- A furniture change is a YAML edit; a variant is a few lines with `extends`. The building is written once.
- The datasets shrink (no inlined meshes in world USDs) and stop duplicating models per world, but a world is
  only usable after composing it (the download script does this).
- Model names become USD prim names (`#` becomes `_`, as sdf2usd does) and MuJoCo name prefixes; two layout models
  must not map to the same prim name.
- A static model placed dynamic needs a diagonal inertia in its SDF (the USD composer says so otherwise).
- A symlink install keeps links to deleted world files; `known_worlds` skips them.
- Random objects and GPSR objects are tasks (amended 2026-12-08; first written as layouts that `extends` the base
  world): `random_world.launch.py`, `scripts/generate_random_task.py` and `scripts/generate_gpsr_task.py` write a task
  for the base world, which a launch spawns into the world (`task:=`, amended 2026-12-11) in every simulator, so no world SDF is
  edited and the world stays furniture only. What can be placed is `config/object_catalog.yaml` (category written by
  hand, radius and bounding box measured); where is `config/model_surfaces.yaml` (the surfaces of a furniture model,
  in the model frame), which a task's `random:` block and `on_surface` name. Objects are free bodies; furniture and
  the people of a GPSR task are static. One overlap rule, radius + radius, serves the random objects and the world
  reset (`randomization/clearance.py`).
