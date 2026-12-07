# ADR 0004: SimReady assets on demand

Status: accepted (2026-12-07), project `sim-worlds` milestone M4

## Context

[nvidia/simready-assets](https://huggingface.co/datasets/nvidia/simready-assets) (CC-BY-4.0, about 2500 packages,
many household: food, grocery, kitchenware, dishware) ships one directory per asset:

```text
<asset>/com.nvidia.simready.packaging.json         package_id, license, hashes
<asset>/.metadata/com.nvidia.simready.root_usds.json   the root USD (simready_usd/sm_<asset>_01.usd[a])
<asset>/.metadata/LICENSE.txt                      CC-BY-4.0 text
<asset>/simready_usd/sm_<asset>_01.usd[a]          root: Z-up, 1 m, defaultPrim /RootNode, variant sets
                                                   PhysX / MuJoCo / Newton (Disabled | Enabled, default Disabled),
                                                   SimReady_Metadata: mass, asset_extents, asset_license, ...
<asset>/simready_usd/payloads/...                  geometry (crate), materials (MDL + textures), physics
```

Probed packages (mug, tray, tomato soup can) have one rigid body `/RootNode/Geometry/<obj>` and one mesh under it
that is both visual and collider, with `physics:mass` authored on the mesh. PhysX collides with an SDF of the mesh,
the MuJoCo variant with its convex hull. Packages come in two packaging generations (`runnables/physics/*.usd` or
`payloads/<Sim>/enabled.usda` behind the variants); the root USD hides the difference.

## Decision (1 and 4: user, 2026-12-07)

1. **Fetch on demand, never re-host.** An asset is downloaded from nvidia/simready-assets when a scene or a spawn
   asks for it, at a pinned dataset revision, into a local cache; it is not added to team-sobits/sobits_sim_assets.
   The cache is `<asset root>/simready/` (`$SOBITS_SIMREADY_ROOT` overrides): inside `export/` so the host Isaac
   runner and the container see the same path, and excluded from `publish_sim_assets.py` (`layout.SIMREADY`).
2. **One uri, per-simulator files.** Scenes and `SceneClient.spawn` name an asset `simready://<asset>`
   (`simready://<asset>@<revision>` pins another revision). The cache holds per asset:

   ```text
   simready/_src/<revision>/<asset>/        the package as downloaded (LICENSE and metadata included)
   simready/<asset>/<asset>.usda            Isaac: references the root USD with the PhysX variant enabled,
                                            shifted by the inverse rigid body transform
   simready/<asset>/<asset>.xml, meshes/    MuJoCo: one free body (mass from the package, collision per below)
   simready/<asset>/model.sdf, meshes/      Gazebo: one link, same mesh and mass
   simready/<asset>/simready.json           provenance: revision, package_id, license, author, mass, extents,
                                            rigid body path, per-simulator status (ok | failed: reason)
   ```

   All three need pxr (the body transform and the mesh live in binary crate layers for some packages), so
   `scripts/import_simready.py` builds them in a Python with `usd-core` (`$SOBITS_SIMREADY_PYTHON`, default
   `~/venvs/simready`: usd-core, trimesh, scipy, coacd, mujoco, huggingface_hub), and `SceneClient` /
   `mujoco.scene` run it when a file is missing. The ROS side stays standard library (`importers.simready`).
3. **One frame.** An asset's pose is its rigid body prim's frame in every simulator: Isaac moves that prim, so the
   wrapper shifts the referenced root by the inverse body transform (the body sits 0.037 m above the mug's root,
   0.054 m above the can's) and MuJoCo / Gazebo meshes are written in the body frame.
4. **Try every simulator, flag failures.** A conversion that fails (or that produces a model which does not compile
   / load) is recorded in `simready.json` and the asset is used in the simulators that work; the registry notes
   isaac-only assets.

## Attribution

CC-BY-4.0 asks for credit, a licence link and a note of changes. `config/simready_assets.yaml` lists the assets our
scenes use (asset, revision, title, changes); `check_model_assets.py` checks every `simready://` uri in
`config/scenes/` has an entry. The MuJoCo / Gazebo files are adaptations (mesh re-exported, collision rebuilt), so
`simready.json` and the registry say so. Nothing is redistributed by us, so no NOTICE goes to Hugging Face.

## Findings (M4 live tests, 2026-12-07)

- gz-usd `usd2sdf` turns a SimReady package into an empty static model (variants disabled, instanced geometry, no
  mass), so the Gazebo model is generated from the extracted mesh like the MuJoCo one.
- Gazebo (dartsim) ignores a mesh whose normal count differs from its vertex count, and gzserver crashed when every
  collider of a model was ignored: the OBJs carry per-vertex normals.
- SimReady meshes are often open at seams (not watertight), so concavity is judged against a filled voxel volume:
  the can and the mustard bottle get their convex hull, the mug, bowl and tray a CoACD decomposition.
- `config/scenes/simready_demo.yaml` (tray, mug, tomato soup can, bowl, mustard bottle on the rcw2026_arena laundry
  desk): three seeded resets each in Isaac Sim 6.1, MuJoCo 3.8 and Gazebo Harmonic; every asset rests within
  3-6 mm below its scene pose (the 3 mm drop margin) and the three simulators agree within 1 mm.

## Consequences

- The first spawn of an asset downloads it (a few MB to tens of MB; textures dominate). Offline machines pre-fetch
  with `import_simready.py <asset>...`.
- Mass comes from the package (`physics:mass`); friction / restitution from its `PhysicsMaterialAPI` where the
  simulator file can carry it.
- MuJoCo collision: a convex hull fills cups, bowls and trays, so concave assets get a CoACD decomposition
  (`--collision coacd`, the default for assets whose hull volume is much larger than the mesh volume).
