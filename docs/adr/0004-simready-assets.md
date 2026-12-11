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

## Decision (1 and 4: user, 2026-12-07; Gazebo / MuJoCo through a fixed usd2sdf: user, M4 follow-up)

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
   simready/<asset>/model.sdf, gz/          Gazebo: one link, converted by gz-usd usd2sdf
   simready/<asset>/<asset>.xml, assets/    MuJoCo: one free body, converted from model.sdf by gz-mujoco sdf2mjcf
   simready/<asset>/simready.json           provenance: revision, package_id, license, author, mass, extents,
                                            rigid body path, per-simulator status (ok | failed: reason)
   ```

   All three need pxr (the body transform and the mesh live in binary crate layers for some packages), so
   `scripts/import_simready.py` builds them in a Python with `usd-core` (`$SOBITS_SIMREADY_PYTHON`, default
   `~/venvs/simready`: usd-core, numpy, mujoco, huggingface_hub) and the converters (`$USD2SDF_BIN`,
   `$SDF2MJCF_BIN`), and `SceneClient` / `mujoco.scene` (now `mujoco.world`) run it when a file is missing. The ROS side stays standard
   library (`importers.simready`).
3. **One frame.** An asset's pose is its rigid body prim's frame in every simulator: Isaac moves that prim, so the
   wrapper shifts the referenced root by the inverse body transform (the body sits 0.037 m above the mug's root,
   0.054 m above the can's); the Gazebo model drops usd2sdf's link pose (that same transform), so its model frame
   is the body frame, and the MuJoCo model inherits it.
4. **Try every simulator, flag failures.** A conversion that fails (or that produces a model which does not compile
   / load) is recorded in `simready.json` and the asset is used in the simulators that work; the registry notes
   isaac-only assets.

## Attribution

CC-BY-4.0 asks for credit, a licence link and a note of changes. `config/simready_assets.yaml` lists the assets our
scenes use (asset, revision, title, changes); `check_model_assets.py` checks every `simready://` uri in
`config/scenes/` has an entry. The MuJoCo / Gazebo files are adaptations (mesh re-exported, collision rebuilt), so
`simready.json` and the registry say so. Nothing is redistributed by us, so no NOTICE goes to Hugging Face.

## Findings (M4 live tests, 2026-12-07)

- gz-usd `usd2sdf` first turned a SimReady package into an empty static model, so the M4 importer extracted the mesh
  and wrote MJCF / SDF itself. The M4 follow-up fixed usd2sdf instead (gz-usd branch `feat/usd2sdf-rigid-bodies`):
  instance proxies, links at rigid bodies below the model prim, dynamic models, mass and inertia summed over the
  colliders' MassAPI, `physics:approximation` as SDF mesh optimization, physics material friction, textures from
  resolved (absolute) asset paths and embedded in the COLLADA meshes, faceVarying / indexed `st` and normals, and the
  whole mesh as the collision of a mesh with GeomSubsets. Gazebo and MuJoCo files now come from usd2sdf and
  sdf2mjcf; the builtin writers are gone.
- SimReady packages author mass properties on the collider, and Isaac uses them as they are; some are wrong. In
  Isaac Sim 6.1, with the authored inertia removed so PhysX computes it from the collider at the package mass: mug
  about 20x PhysX's and above m r_max^2 (impossible for a 0.1 kg mug of its size), bowl 2.4x with Izz above
  m r_max^2, mustard bottle with its long axis on y and its centre of mass 2 cm high; can 1.2x and tray within 10%
  (plausible). Released 25 degrees tilted, the mug rocks for over 2 s with the package's values and settles in
  0.25 s with PhysX's.
- Gazebo (dartsim) ignores a mesh whose normal count differs from its vertex count, and gzserver crashed when every
  collider of a model was ignored: the OBJs carry per-vertex normals.
- SimReady meshes are often open at seams (not watertight), so concavity is judged against a filled voxel volume:
  the can and the mustard bottle get their convex hull, the mug, bowl and tray a CoACD decomposition.
- `config/scenes/simready_demo.yaml` (tray, mug, tomato soup can, bowl, mustard bottle on the rcw2026_arena laundry
  desk): three seeded resets each in Isaac Sim 6.1, MuJoCo 3.8 and Gazebo Harmonic; every asset rests within
  3-6 mm below its scene pose (the 3 mm drop margin) and the three simulators agree within 1 mm. With the
  usd2sdf / sdf2mjcf files: Gazebo and MuJoCo three resets each, assets 0-5 mm below their poses, the two within
  3 mm (Isaac wrapper unchanged).

## Consequences

- The first spawn of an asset downloads it (a few MB to tens of MB; textures dominate). Offline machines pre-fetch
  with `import_simready.py <asset>...`.
- Mass comes from the package (`physics:mass` on the colliders); friction from its `PhysicsMaterialAPI` (dynamic
  friction as ODE mu); restitution is not carried to SDF / MJCF.
- Centre of mass and inertia: the importer checks the package's against the collider's at the package mass
  (`importers/simready_inertia.py`; a closed mesh exactly, an open one as its convex hull, which matches PhysX for the
  five demo assets) and rejects values beyond m r_max^2, breaking the triangle inequality, more than 1.5x off on a
  body axis or with the centre of mass 10% of the extent away. A value pinned in `config/simready_assets.yaml`
  (`inertia:`; mug, bowl and mustard bottle carry PhysX's) wins; otherwise a rejected package value is replaced by
  the collider's. Every asset fetched on demand is checked, and `simready.json` records the package's, the
  collider's, the problems and which one is used. All three simulators get the same values (Isaac: MassAPI on the
  rigid body in the wrapper; Gazebo: the link inertial; MuJoCo: from the SDF).
- Colliders: Gazebo decomposes the mesh itself (`<mesh optimization="convex_decomposition">`, from PhysX's `sdf`
  approximation); MuJoCo gets CoACD hulls from sdf2mjcf, since a single convex hull fills cups, bowls and trays.
- The importer needs the converters: gz-usd usd2sdf with the fixes above (a stock build gives the empty static model
  and the asset is flagged failed for Gazebo and MuJoCo) and gz-mujoco sdf2mjcf.
