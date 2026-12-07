# ADR 0006: Worlds as a shell plus a YAML layout

Status: proposed (2026-12-07), project `sim-worlds` milestone M6. Decisions 1-3 by the user, 2026-12-07.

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
   present at start), with a uri (`model://`, `simready://`, `toxsam://`) and a pose in the scene-file format.
   `extends` and `remove` make a variant of another layout. `worldgen/layout.py` loads layouts.
2. **Composed at load, not spawned.** The furniture is part of the world each simulator loads; it changes per
   launch, not per reset. Dynamic objects keep being placed per reset by `SceneResetter` (ADR 0003).
   - Gazebo: the expanded shell SDF plus one `<include>` per model (`layout.compose_sdf`).
   - Isaac Sim: a small layer that sublayers the exported shell USD and references each model's exported USD at
     its pose (`worldgen/usd_world.py`). A static model placed from a dynamic model's USD gets its
     RigidBodyAPI / MassAPI deleted, as sdf2usd exports a static include.
   - MuJoCo: the exported shell MJCF plus each model's exported MJCF at its pose, fixed bodies for static models
     and free bodies for dynamic ones; names prefixed `<entity>/`, assets shared per model (`mujoco/world.py`).
3. **Hugging Face holds shells, models and layouts.** The datasets hold the exported shells (SDF, USD, MJCF), the
   models (as today) and the layout YAMLs; no composed worlds. `download_sim_assets.py` composes the worlds after a
   download, so local users keep the same `export/` paths. Removing the full worlds from the datasets is a
   deletion the user confirms when it happens.
4. **Migration is checked, not copied by hand.** `scripts/split_world.py` splits a world xacro (top-level
   `model://` includes become layout models; ground planes, doors, includes inside xacro blocks or with xacro
   expressions stay in the shell). The composed worlds are compared with the old exports for every world and both
   `closed` values: `compare_world_layout.py` (SDF elements), `compare_world_mjcf.py` (compiled bodies and
   geoms), `compare_world_usd.py` (colliders, rigid bodies, visual meshes, joints, lights).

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

## Consequences

- A furniture change is a YAML edit; a variant is a few lines with `extends`. The building is written once.
- The datasets shrink (no inlined meshes in world USDs) and stop duplicating models per world, but a world is
  only usable after composing it (the download script does this).
- Model names become USD prim names (`#` becomes `_`, as sdf2usd does) and MuJoCo name prefixes; two layout models
  must not map to the same prim name.
- A dynamic layout model needs a model whose USD has a rigid body; the USD composer refuses otherwise.
