# ADR 0005: ToxSam importer

Status: accepted (2026-12-07), project `sim-worlds` milestone M5; amended the same day: models are built on demand
and never uploaded to our Hugging Face datasets (user decision), like SimReady assets (ADR 0004)

## Context

[ToxSam/open-source-3D-assets](https://github.com/ToxSam/open-source-3D-assets) is an index of CC0 3D models, not a
file host:

```text
data/projects.json              18 collections (all Polygonal Mind, all "CC0"): id, name, license, asset_data_file
data/assets/pm-<project>.json   991 assets: id, name, model_file_url, format (GLB), metadata.github_path,
                                metadata.file_size, metadata.attributes (Category, Type, Function, ...)
```

The GLBs live in [ToxSam/cc0-models-Polygonal-Mind](https://github.com/ToxSam/cc0-models-Polygonal-Mind). The
licence is recorded per collection, not per asset. The models are game and avatar props: Y-up (glTF), no physics,
and no fixed scale. In avatar-show, the jar is 0.41 m tall, the desk bin 0.77 m and the book 0.34 m long, while
the coffee cup is close to real size. `arm_chair` in models/ came from this collection by hand before M5.

## Decision

A ToxSam model is used through `toxsam://<name>`, wherever a scene or `SceneClient.spawn` takes a uri (Gazebo and
Isaac Sim spawn the cached file, MuJoCo pools the cached MJCF into the scene). `<name>` is a recipe in
`config/toxsam_assets.yaml`. `importers/toxsam.py` (stdlib + PyYAML) resolves the uri and runs
`scripts/import_toxsam.py` (`importers/toxsam_build.py`, in `$SOBITS_TOXSAM_PYTHON`, default the SimReady venv) when
the files are missing or the recipe changed. Nothing goes to our Hugging Face datasets: `publish_sim_assets.py` never
uploads `toxsam/`, and the models are not in `models/` or `config/model_assets.yaml`.

1. **Pinned sources.** Both repositories are read at fixed commits (`INDEX_REVISION`, recipe `revision`). The recipe
   `url` links the GLB at that commit, and the GLB size is checked against the index. Downloads and builds are
   cached in `<asset root>/toxsam/`.
2. **Licence.** The collection's licence is recorded as an SPDX id in the recipe. The models are only built locally,
   so no visibility applies; `check_model_assets.py` rejects an unknown licence.
3. **Real size required.** Each recipe gives `height`, `length` (largest extent) or `scale`, because the GLB scale
   means nothing. The scaled model must fall within the typical largest-extent range of its ToxSam `Type`
   (`SIZES`; for example a mug is 0.06–0.20 m). This catches a wrong axis or unit; `force: true` overrides it.
4. **One frame.** The model origin is the bottom centre of the scaled mesh, Z-up, so a pose's z is the surface the
   object stands on. The visual is the GLB, byte-identical, with `<scale>` and a pose (offset, roll +pi/2).
   Gazebo, gz-usd sdf2usd and gz-mujoco sdf2mjcf all honour both.
5. **Convex collision.** CoACD (threshold 0.05) splits the scaled mesh into at most 16 parts of at most 64 vertices
   each (`meshes/collision/<name>_NN.obj`, with vertex normals). Each part is one plain mesh `<collision>`.
   Gazebo uses the parts as they are, sdf2usd gives each part PhysX's convex decomposition (one hull each), and
   sdf2mjcf's decomposition keeps one hull per part. All three simulators therefore collide with the same shapes,
   and cups, jars and bins stay open.
6. **Inertia from the collision.** A dynamic recipe needs `mass`. Centre of mass and inertia come from the
   collision parts at that mass with uniform density (`assets.mass_properties.from_parts`). `static: true` writes
   no inertial.
7. **Review.** `import_toxsam.py --add` appends a recipe with `confirmed: false`. `check_model_assets.py` lists it
   as pending and fails when a scene uses an unconfirmed or missing recipe.
8. **Rebuilds.** `toxsam.json` records the recipe fields that decide the files plus `BUILDER` (the builder's
   version); a change of either rebuilds the model on next use. A failed build is reported, not retried, until one
   of them changes (rerun `import_toxsam.py <name>` by hand).

## Findings (M5, 2026-12-07; avatar-show: CoffeeMug, Jar, Book, Paper_Ball, desk_bin)

- Imported as `toxsam_coffee_mug` (0.095 m tall, 0.30 kg; a cup on a saucer), `toxsam_jar` (0.16 m, 0.35 kg),
  `toxsam_book` (0.24 m, 0.40 kg), `toxsam_paper_ball` (0.07 m, 0.01 kg) and `toxsam_desk_bin` (0.30 m, 0.60 kg).
  All pass gz sdf, the USD check and the MuJoCo drop check of the build, and the registry check.
- `config/scenes/toxsam_demo.yaml` (all five on the rcw2026_arena laundry desk) through `SceneResetter`, 3 seeded
  resets each, the files built on first use: Gazebo (sobit_home bringup) and Isaac Sim 6.1 rest every model 2-4 mm
  below its scene pose (3 mm drop margin). MuJoCo 3.8 (sobit_home, pooled) also resets 3/3, but the book ends
  15-17 mm and the mug 4-5 mm below; see the last finding.
- Drop test, 5 cm onto a floor, plus a paper ball dropped 0.45 m into the bin:
  - Gazebo Harmonic: everything rests between -0.8 and +1.2 mm of its origin, and the ball's lowest point is at
    0.030 m on the bin floor.
  - Isaac Sim 6.1: everything rests within 1 mm, and the ball's lowest point is at 0.030 m on the bin floor.
  - MuJoCo 3.8: everything rests within 1.5 mm, and the ball stops at z 0.030 m for three drop points.
  - Renders in all three show the models upright, textured and standing on the floor. The GLBs have normals and
    texture samplers, so they need none of the fixes the `rcw26_*` GLBs needed.
- Uncapped, CoACD split the bin's floor into four quadrants (38 parts in all). In MuJoCo a ball dropped onto their
  shared corner sank 2 cm into the floor, because the contact normals point sideways at the seam. With 16 parts
  the floor is one hull, and the ball rests on it from every drop point tried.
- Unlimited hull vertices (894 on the cup's base) made MuJoCo creep at rest: 3 deg and 2 mm in 20 s, as its plane
  contacts switch between equally deep coplanar vertices. At 64 vertices, PhysX's default hull limit, the creep is
  0.1 deg / 0.8 mm for the cup and 0.6 deg / 1.2 mm for the book. SimReady's mustard bottle turns 3 deg in the same
  test. 16 vertices removed the creep, but CoACD's decimation cut the book cover to a third of its volume and moved
  the centre of mass 2 cm, so 64 it is. Gazebo and Isaac Sim stay still with either.
- The first build gave each part `optimization="convex_hull"` and OBJs without normals. Gazebo then spent 4-9 s on
  the sim thread per first spawn; ros_gz_sim 1.0.22's spawn_entity timed out (5 s) and its simulation_interfaces
  state lost entities (`get_entity_state` said not found for models `gz model --list` showed). dartsim also ignores
  a mesh without normals. With normals and plain mesh collisions every spawn returns at once and all models are
  listed; Gazebo now collides with the exact parts (rest 0.8-1.2 mm instead of 1.6-2.7 mm).
- MuJoCo sinking on the laundry desk is not a ToxSam problem. The robot MJCFs (sobit_home, sobit_light) set
  `<flag multiccd="disable"/>`; between two convex meshes that leaves one contact point. A 0.4 kg box on a static
  1.15 x 0.6 x 0.03 m mesh slab sinks 20 mm with it (4 contacts and no sinking without it, MuJoCo 3.8.1 and 3.12),
  and a thin plate falls through. The desk's top hull (302 vertices from the world export) adds to it: with
  multiccd on, capping the desk hulls at 32 vertices puts the book 1.6 mm and the mug 0.4 mm from the desk top.
  Changing either changes robot and eval physics, so it is left to a separate decision.
- Follow-up (user's decision, the same day), applied to every MuJoCo export, not only the desk:
  - urdf2usd_ros no longer writes `multiccd="disable"` into the robot MJCFs (MuJoCo's default, as the YUBI build
    already had).
  - multiccd alone left the book 10 mm in the desk, and more `ccd_iterations` changed nothing. The hull size is the
    cause. gz-mujoco sdf2mjcf got `--max-hull-vertices`, and every world, model, SimReady and ToxSam MJCF is now
    exported with `maxhullvert="64"` on its collision meshes (`export.MJCF_MAX_HULL_VERTICES`, PhysX's default
    hull limit, so Isaac Sim and MuJoCo use hulls of the same size). On the desk, 128 still left the book 9 mm low;
    64 puts every model within 0.5 mm of the top.
- CoACD pads each part by about 1 mm, so the collision reaches about 1 mm below the mesh bottom. Thin walls
  (the bin's) become thicker in the collision (3x the mesh volume), but the inside stays open.

## Consequences

- The first use of a `toxsam://` uri needs a Python with numpy, scipy, trimesh, PyYAML, coacd and mujoco
  (`~/venvs/simready`), the converters (`SDF2USD_BIN`, `USD_PATH`, `SDF2MJCF_BIN`) and network access to GitHub raw
  (about 30 s per model). Without coacd the whole mesh becomes one convex hull, which fills cups and bins.
- Every machine builds the same files from the same recipe and commits (CoACD runs with seed 0); our datasets
  carry no ToxSam files, so there is nothing to keep in sync.
- Moving to a newer ToxSam commit is a change of a recipe's `revision` (and `url`), or of `INDEX_REVISION`.
- Mass is a guess the importer cannot check. The recipe records it.
