# ADR 0002: one simulation_interfaces scene layer for Gazebo, Isaac Sim and MuJoCo

Status: accepted (2026-12-07), project `sim-worlds` milestone M2

## Context

Runtime scene control (spawn, move, remove, reset objects) has three implementations today, all in
sobits_vla_tools (`sobits_vla_common`) or untracked:

| simulator | today | through |
|---|---|---|
| Gazebo Harmonic | `world_reset_node` + `gz_utils` | bridged `ros_gz_interfaces` services, `gz` CLI fallback |
| Isaac Sim 6.1 | `isaac_scene.IsaacScene` | simulation_interfaces (`isaacsim.ros2.sim_control`) |
| MuJoCo 3.8 | `export/_staging_mujoco/sim_shim.py` (untracked) | a simulation_interfaces server over mujoco_ros2_control, cup / plate hard-coded |

Probed on 2026-12-07 (ros_gz_sim 1.0.22 `gzserver`, simulation_interfaces 1.5.0), the three simulators answer the
same requests differently:

| | Gazebo (`/gzserver/...`) | Isaac Sim (`/...`) | MuJoCo |
|---|---|---|---|
| entity name | model name (`trash_box`) | prim path (`/trash_box`, rigid child for moves) | body name |
| spawn a taken name | `RESULT_OPERATION_FAILED`, generic message | `NAME_NOT_UNIQUE` | `NAME_NOT_UNIQUE` (shim) |
| delete | real delete; a missing entity fails | real delete, but deleting a physics prim while playing breaks ros2_control and sensor views | not possible at runtime |
| reset_simulation | back to the world file, spawned models removed | stage reset | keyframe `home` (`reset_world`) |
| spawn formats | sdf, urdf; `model://` works | usd (file path) | none (bodies must be in the MJCF) |
| robot pose | set_entity_state on the model | `/isaac_sim/set_robot_state` (articulation teleport, urdf2usd_ros runner) | fixed base |

## Decision

1. `sobits_sim_worlds.sim_control` holds one client, `SceneClient(node, sim, ...)`, used for all three simulators.
   Its operations are what a scene randomizer needs: `spawn` (spawn or, if the name exists, teleport), `set_pose`,
   `get_pose`, `remove`, `entities`, `reset`. The per-simulator differences above live in one table of
   `SimProfile`s (`sim_control/profiles.py`, no ROS imports, unit-tested): service prefix, entity naming, URI
   resolution (`model://<m>` stays for Gazebo, becomes `<asset_root>/usd/models/<m>/<m>.usda` for Isaac), and
   whether remove deletes or parks.
2. Remove = delete in Gazebo; park (teleport to a slot off the arena) in Isaac, done by the client; delete in MuJoCo,
   where the server parks. A later spawn of the same name teleports it back. This is D11 (show / hide = spawn /
   delete) with "park" where a simulator cannot delete safely.
3. A taken name is detected per profile: `NAME_NOT_UNIQUE`, or (Gazebo) a failed spawn of a name `get_entities`
   lists. The Gazebo service prefix `/gzserver` comes from `world.launch.py`, which runs only gzserver (2026-12-07).
   Gazebo moves go through Gazebo's own `/world/<world>/set_pose` (`sim_control.gz_native`, gz-transport, no ROS
   bridge): gzserver's `set_entity_state` leaves a persistent velocity command on the model, so a teleported object
   stops falling and a robot's wheels slip.
4. (Superseded 2026-12-11, see the amendment below.) MuJoCo gets a tracked, generic server, `sobits_sim_worlds.mujoco.sim_server` (from `sim_shim.py`). Entities are
   the free-joint bodies of the scene MJCF, read from the file at start; nothing is hard-coded. Objects that can be
   spawned are a pool compiled into the scene by `mujoco.scene` (`objects={entity: model}`): each is a free body named
   after the entity, parked off the arena in the `home` keyframe and listed in a `<custom><text name="sobits_pool">`
   entry. spawn teleports a parked pool body in, delete parks it, reset restores the keyframe. The robot (fixed base)
   answers get / set as before. The shim's extras for the YUBI eval (identity ground-truth odometry, the reset
   watchdog, "spawn of an unknown name succeeds") are opt-in parameters, so the server can replace the shim.
5. Version-specific details (Isaac Sim 6.1 vs 6.2, simulation_interfaces 1.5 vs 2.x `Resource`) stay behind the
   profiles and the client.

## Consequences

- The scene randomizer moved here in M3 calls one client; sobits_vla_tools' `world_reset_node` switches to it then.
  M2 does not change sobits_vla_tools.
- World bodies converted by gz-mujoco carry link names (`link_17`), not model names: in MuJoCo only the pool and
  bodies named in the world MJCF can be addressed by name. Naming bodies after models needs a gz-mujoco change and a
  re-export (not in M2).
- `scripts/scene_demo.py` runs spawn / move / replace / remove / reset on any of the three; M2 is done when it passes
  on rcw2026_arena in all three.
- (Superseded 2026-12-11.) MuJoCo needs the objects up front: `mujoco_minimal ... sim_server:=true scene_objects:="<entity>=<model> ..."`
  compiles the pool, adds a free_joints publisher for the scene's free bodies to the robot's plugins YAML and starts
  the server.

## Result (2026-12-07)

`scene_demo.py --at -1.5 -2.0` with trash_box and rcw26_cushion passes 16 / 16 on rcw2026_arena in Gazebo Harmonic
(gzserver), Isaac Sim 6.1 (urdf2usd_ros runner, headless) and MuJoCo 3.8 (sobit_home, `sim_server:=true`).
bag_black, the first choice for the second model, tumbles in Isaac Sim (its link is authored flipped 0.38 m above the
model origin with unit inertia) and lands 0.5 m off: an asset problem for M4, not a scene-layer one.

## Amendment: the world reset node lives here (user, 2026-12-08)

The table under Context describes the simulators' own `reset_simulation`. The world reset node itself moved from
sobits_vla_tools to this package (`world_reset_node.py`, ADR 0003 amendment of 2026-12-08) and serves
`simulation_interfaces/srv/ResetSimulation` too, at `~/reset_simulation`: `SCOPE_STATE` (or `SCOPE_DEFAULT` /
`SCOPE_ALL`) resets the robot and the task through this client, `SCOPE_SPAWNED` removes the task's objects. It does
not call the simulator's `reset_simulation`.

## Amendment (2026-12-11): MuJoCo through mujoco_sim_server, world first

Decision 4 and the pool are replaced. MuJoCo runs as Gazebo does: `sim_world.launch.py simulator:=mujoco` starts
`mujoco_sim_server` from the mujoco_ros2_control fork (branch `feat/runtime-spawn`) on the composed world MJCF, and
robots and objects are spawned into it at runtime (the scene is rebuilt with `mjSpec`, the running state carried).
The server implements spawn / delete / get / set state, `reset_simulation` (state, time, spawned) and lists the
world's own free bodies as entities (an entity's pose is its model frame, as spawned, for get / set
state too; ground truth is its root body's); robots get ros2_control through `MujocoRemoteSystem`, ground truth on
`<ns>/mujoco/ground_truth`, cameras and lidars from the server. The profile resolves `model://`, Fuel and the
on-demand uris to an MJCF made spawnable (`mujoco.world.spawnable`, cached under `<asset root>/mujoco_spawn`).

Removed: `mujoco.sim_server` and its script, the pool (`mujoco.scene --object`, `profiles.pool_model`), the
free_joints publisher (`mujoco.plugins`), `mujoco.entities`, and the world + robot merge (`mujoco.scene`,
`mujoco_scene.py`) with the 0.1.2 bringups that used it (SOBIT HOME / LIGHT / PRO now spawn through
`sim_launch.mujoco_robot`). The YUBI eval extras of the old server (identity odometry, the reset watchdog, accepting
unknown names) are not carried over: the eval configs in sobits_vla_tools decide what replaces them. Free-body poses
come from `get_entity_state` instead of the free_joints topic.

`scene_demo.py --sim mujoco --at 1.1 -1.0` passes 16 / 16 on rcw2026_arena against the new server; (-5, 1.5) moves
the box into a wall there.
