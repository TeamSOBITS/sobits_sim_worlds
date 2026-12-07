# ADR 0005: ToxSam importer

Status: accepted (2026-12-07), project `sim-worlds` milestone M5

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

The importer (`importers/toxsam.py`, CLI `scripts/import_toxsam.py`) turns one asset into a Gazebo model in
`models/<name>/` plus a registry entry. The USD and MJCF come from the normal export (`export_sim_formats.py
--models <name>`), and the model is published with `publish_models.py` like any other. CC0 allows re-hosting, unlike
SimReady (ADR 0004).

1. **Pinned sources.** Both repositories are read at fixed commits (`INDEX_REVISION`, `FILES_REVISION`). The
   registry `url` links the GLB at that commit, and the GLB size is checked against the index. Downloads are cached
   in `export/toxsam/`, which is never published.
2. **Licence gate.** The collection's licence maps to an SPDX id and a Hugging Face repo: CC0 and CC-BY go public;
   any other licence (non-commercial or unknown) goes private, keeping its name (D5).
3. **Real size required.** `--height`, `--length` (largest extent) or `--scale` is mandatory, because the GLB scale
   means nothing. The scaled model must fall within the typical largest-extent range of its ToxSam `Type`
   (`SIZES`; for example a mug is 0.06–0.20 m). This catches a wrong axis or unit; `--force` overrides it, and the
   override is recorded in the registry note.
4. **One frame.** The model origin is the bottom centre of the scaled mesh, Z-up, so a pose's z is the surface the
   object stands on. The visual is the GLB, byte-identical, with `<scale>` and a pose (offset, roll +pi/2).
   Gazebo, gz-usd sdf2usd and gz-mujoco sdf2mjcf all honour both.
5. **Convex collision.** CoACD (threshold 0.05) splits the scaled mesh into at most 16 parts of at most 64 vertices
   each (`meshes/collision/<name>_NN.obj`). Each part is one `<collision>` with `<mesh optimization="convex_hull">`.
   Gazebo uses the hulls directly, sdf2usd gives each part PhysX's convex decomposition (one hull each), and
   sdf2mjcf's decomposition keeps one hull per part. All three simulators therefore collide with the same shapes,
   and cups, jars and bins stay open.
6. **Inertia from the collision.** A dynamic model needs `--mass`. Centre of mass and inertia come from the
   collision parts at that mass with uniform density (`assets.mass_properties.from_parts`), so
   `check_model_assets.py`'s inertia check passes by construction. `--static` writes no inertial.
7. **Review before publishing.** The registry entry has `source: toxsam` and `confirmed: false`.
   `check_model_assets.py` lists the model as pending, and `publish_models.py` refuses to run until someone has
   looked at the model and set `confirmed: true`.

## Findings (M5, 2026-12-07; avatar-show: CoffeeMug, Jar, Book, Paper_Ball, desk_bin)

- Imported as `toxsam_coffee_mug` (0.095 m tall, 0.30 kg; a cup on a saucer), `toxsam_jar` (0.16 m, 0.35 kg),
  `toxsam_book` (0.24 m, 0.40 kg), `toxsam_paper_ball` (0.07 m, 0.01 kg) and `toxsam_desk_bin` (0.30 m, 0.60 kg).
  All pass gz sdf, validate_usd, validate_mjcf and the registry / inertia check.
- Drop test, 5 cm onto a floor, plus a paper ball dropped 0.45 m into the bin:
  - Gazebo Harmonic: everything rests between -0.4 and +2.7 mm of its origin, and the ball stops on the bin floor
    (z 0.034 m).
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
- CoACD pads each part by about 1 mm, so the collision reaches about 1 mm below the mesh bottom. Thin walls
  (the bin's) become thicker in the collision (3x the mesh volume), but the inside stays open.

## Consequences

- An import needs a Python with numpy, scipy, trimesh and coacd (`~/venvs/simready`), and network access to GitHub
  raw. Without coacd the whole mesh becomes one convex hull, which fills cups and bins: re-import with coacd.
- New ToxSam models are not published until reviewed (`confirmed: true` in config/model_assets.yaml). Until then
  `publish_models.py` stops for all models, because unconfirmed entries are errors in its `--publishable` check.
- Moving to a newer ToxSam commit is a change of `INDEX_REVISION` / `FILES_REVISION`. Already imported models keep
  the URL of the commit they came from.
- Mass is a guess the importer cannot check. The registry `changes` field records it.
