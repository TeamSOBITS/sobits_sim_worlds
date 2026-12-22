<a name="readme-top"></a>

[EN](README.md) | [JA](README.ja.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

![sobits_sim_worlds: the same world in Gazebo, Isaac Sim and MuJoCo](img/sim_worlds_overview.jpg)

# SOBITS Sim Worlds

<!-- Table of contents -->
<details>
   <summary>Table of Contents</summary>
   <ol>
    <li>
      <a href="#overview">Overview</a>
    </li>
    <li>
      <a href="#setup">Setup</a>
      <ul>
        <li><a href="#requirements">Requirements</a></li>
        <li><a href="#installation">Installation</a></li>
      </ul>
    </li>
    <li>
    <a href="#usage">Usage</a>
      <ul>
        <li><a href="#launch-a-fixed-world">Launch a Fixed World</a></li>
        <li><a href="#use-from-a-robot-bringup">Use from a Robot Bringup</a></li>
        <li><a href="#launch-a-random-world">Launch a Random World</a></li>
        <li><a href="#make-the-task-of-a-gpsr-command">Make the Task of a GPSR Command</a></li>
        <li><a href="#reset-a-random-world-at-runtime">Reset a Random World at Runtime</a></li>
      </ul>
    </li>
    <li>
    <a href="#creating-a-new-world">Creating a New World</a>
      <ul>
        <li><a href="#write-a-world-layout">Write a World Layout</a></li>
        <li><a href="#place-random-objects">Place Random Objects</a></li>
        <li><a href="#use-the-random-generation-launch">Use the Random-Generation Launch</a></li>
      </ul>
    </li>
    <li>
    <a href="#worlds-and-furniture-models">Worlds and Furniture Models</a>
      <ul>
        <li><a href="#supported-furniture-list">Supported Furniture List</a></li>
        <li><a href="#adding-a-new-glb-furniture-model">Adding a New GLB Furniture Model</a></li>
      </ul>
    </li>
    <li><a href="#exporting-to-usd-isaac-sim-and-mjcf-mujoco">Exporting to USD (Isaac Sim) and MJCF (MuJoCo)</a>
      <ul>
        <li><a href="#tool-environments">Tool environments</a></li>
      </ul>
    </li>
    <li><a href="#nvidia-simready-assets">NVIDIA SimReady Assets</a></li>
    <li><a href="#toxsam-models">ToxSam Models</a></li>
    <li><a href="#isaac-sim">Isaac Sim</a></li>
    <li><a href="#milestones">Milestones</a></li>
    <li><a href="#references">References</a></li>
   </ol>
</details>


<!-- Repository overview -->
## Overview

Simulation worlds and furniture models for the SOBITS robots, written once and used in three simulators.
A world is a **shell** (`worlds/shells/<shell>.world.xacro`: walls, floor, doors, lights, physics) plus a **layout**
(`config/worlds/<world>.yaml`: the furniture placed in it; the objects are a task's), built from Gazebo models (`models/`)
([ADR 0006](docs/adr/0006-world-layouts.md)). Each simulator composes the world when it starts: Gazebo Harmonic expands the
shell and includes the models; `scripts/export_sim_formats.py` converts the shells and models to USD for Isaac Sim and MJCF
for MuJoCo, where the layout is put together the same way. The picture above is one arena rendered by all three from the
same camera pose.

| Simulator | Format | Where it comes from |
| --- | --- | --- |
| Gazebo Harmonic | SDF | shell xacro expanded + layout models included at launch (`world.launch.py`) |
| Isaac Sim 6.1 | USD | `export/usd/shells/` + `export/usd/models/`, composed at launch (`export_sim_formats.py` + `postprocess_usd.py`) |
| MuJoCo 3.12 | MJCF | `export/mjcf/shells/` + `export/mjcf/models/`, composed at launch and run by `mujoco_sim_server` ([TeamSOBITS fork](https://github.com/TeamSOBITS/mujoco_ros2_control) of mujoco_ros2_control, branch `main`); robots are spawned into it |

The robot bringups (sobit_home, sobit_light, sobit_pro) share one launch layer, [sobits_sim_worlds.sim_launch](sobits_sim_worlds/sim_launch.py),
so switching simulators is one argument; world, spawn pose and sensor flags keep their names:

```bash
ros2 launch sobit_light_bringup sim_minimal.launch.py simulator:=gz     world_model:=rcw2026_arena   # or isaac, mujoco
```

The tools of every simulator find models the same way (`sobits_sim_worlds/assets/sdf_models.py`: `model://` and Gazebo Fuel URLs).
`models/` and `export/` are not in git: [team-sobits/sobits_sim_assets](https://huggingface.co/datasets/team-sobits/sobits_sim_assets)
holds them (`scripts/download_models.py`, `scripts/download_sim_assets.py`), with each model's origin and licence in
`config/model_assets.yaml`.

> [!IMPORTANT]
> The ROS package and the repository were renamed from `sobits_gazebo_worlds` to `sobits_sim_worlds` (it also exports USD and MJCF now; the old GitHub URL redirects).
> In an existing workspace, delete `build/sobits_gazebo_worlds` and `install/sobits_gazebo_worlds` before rebuilding, or ROS keeps
> finding the old package. `source install/setup.bash` now puts `models/` on `GZ_SIM_RESOURCE_PATH` (environment hook), so delete the
> `GZ_SIM_RESOURCE_PATH` lines that older `install.sh` versions added to `~/.bashrc`.

The following features are currently supported:

- One world source for Gazebo (SDF), Isaac Sim (USD) and MuJoCo (MJCF), and one `sim_minimal` launch per robot for all three
- Worlds as a shell plus a YAML layout of furniture, fixed or with moving parts (`extends` / `remove` variants), composed at load; objects are a task's
- Xacro arguments per world (`world_args`, e.g. who sits on each seat of rcw2026_hri)
- Launching worlds with fixed furniture layouts
- Random placement of catalogued objects (YCB) on furniture surfaces, as free bodies
- Random objects as a task's `random:` block (every furniture surface by default, or the surfaces it lists), drawn anew per reset or launch
- Placement-surface size/height estimation from a furniture model's `model.sdf`
- Multi-surface specification for shelves (e.g. `plate1` / `plate2` / `plate3`)
- Object-category restriction via `categories`
- Automatic spawning of `gz_human_sim` human models via `human_count`
- Tasks for GPSR commands (RoboCup@Home CommandGenerator + an LLM plan)
- Saving the generated objects as a task
- Runtime reset of random objects via the world reset node (`simulation_interfaces/srv/ResetSimulation`)

> [!TODO]
> Planned: place and re-color furniture interactively through a GUI.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- Setup -->
## Setup

This section explains how to set up this repository.

### Requirements

First prepare the following environment, then proceed to the installation step.

| System  | Version |
| ------------- | ------------- |
| Ubuntu | 24.04 (Noble Numbat) |
| ROS | Jazzy |
| Gazebo | Harmonic |

> [!NOTE]
> For how to install `Ubuntu` and `ROS`, refer to the [SOBIT Manual](https://github.com/TeamSOBITS/sobits_manual#%E9%96%8B%E7%99%BA%E7%92%B0%E5%A2%83%E3%81%AB%E3%81%A4%E3%81%84%E3%81%A6).

### Installation

1. Move to the `src` folder of your ROS workspace.
   ```sh
   $ cd ~/colcon_ws/src/
   ```
2. Clone this repository.
   ```sh
   $ git clone -b jazzy-devel https://github.com/TeamSOBITS/sobits_sim_worlds.git
   ```
3. Move into the repository.
   ```sh
   $ cd sobits_sim_worlds/
   ```
4. Install the dependencies: Gazebo Harmonic, and next to this repository gz_human_sim, tmc_wrs_gz,
   aws_small_house_world, sobits_interfaces, sobits_robot_descriptor (`jazzy-devel`), the MuJoCo backend
   [mujoco_ros2_control](https://github.com/TeamSOBITS/mujoco_ros2_control) (TeamSOBITS fork, `main`) and the Isaac Sim
   runner [urdf2usd_ros](https://github.com/TeamSOBITS/urdf2usd_ros) (`main`); existing checkouts are kept, then rosdep.
   ```sh
   $ bash install.sh
   ```
5. Download the models (`models/` is not in git, see [Exporting](#exporting-to-usd-isaac-sim-and-mjcf-mujoco)).
   ```sh
   $ python3 scripts/download_models.py   # --public-only without team-sobits access
   ```
6. Build the package.
   ```sh
   $ cd ~/colcon_ws/
   $ colcon build --symlink-install
   ```

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- Usage -->
## Usage

### Launch a Fixed World

Launch [world.launch.py](launch/world.launch.py) with the `world` argument: a layout name from [config/worlds](config/worlds/) (e.g. `rcw2026_arena`), a world file from [worlds/](worlds/), `wrs`, `small_house`, or an absolute path. It composes a layout (shell + models; a layout's own `closed:` wins over `closed:=`), expands xacro, sets `GZ_SIM_RESOURCE_PATH` (no `~/.bashrc` line needed) and runs the world in ros_gz_sim `gzserver`, which serves [simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces) under `/gzserver` (spawn, delete, entity state, pause, reset; see `sobits_sim_worlds.sim_control.SceneClient`). The GUI attaches with `gz sim -g` unless `headless:=true`; `paused:=true` pauses the world once it is up (`ros2 run sobits_sim_worlds sim_state.py play` resumes it).

```sh
$ ros2 launch sobits_sim_worlds world.launch.py world:=rcw2026_arena closed:=true
```

`world_args` passes more args to the world, space separated `name:=value`: the shell's xacro args (`doors`,
`door_<name>`) and the layout's `args:`. rcw2026_hri takes one per seat (`person_sofa`, `person_chair_left`,
`person_chair_right`, `person_sofa_leather_left`, `person_sofa_leather_right`): a seated person model, or `none` for a
free seat; its layout gives the defaults.

The two entrance doors of the arenas (`arena_door_upper`, `arena_door_lower`; rcw2026_arena and every world of the
RoboCup Japan Open arena shell) are hinged and closed at start. They open by command, or when the robot pushes them:

```console
$ gz topic -t /model/arena_door_lower/joint/hinge/0/cmd_pos -m gz.msgs.Double -p 'data: 1.5708'   # 0.0 closes
$ gz topic -t /model/arena_door_lower/joint/handle_turn/0/cmd_pos -m gz.msgs.Double -p 'data: 0.6'   # press the lever handle (0.0 releases; it does not latch the door)
$ ros2 run sobits_sim_worlds door_demo.py --open
```

`world_args:="doors:=open"` (or a layout's `doors:` key) starts them open; `doors:=none` leaves the doors out (the gaps stay open,
as in `rcw2026_hri`).

```sh
$ ros2 launch sobits_sim_worlds world.launch.py world:=rcw2026_hri world_args:="person_sofa:=owada_sitting person_chair_right:=none"
```

### Use from a Robot Bringup

The SOBITS robots (sobit_home, sobit_light, sobit_pro) build their `sim_minimal` and `real_minimal` launchers from [sobits_sim_worlds.sim_launch](sobits_sim_worlds/sim_launch.py), so the arguments they share have one name and one default on every robot:

| Argument | Default | Description |
| --- | --- | --- |
| `simulator` | `gz` | `sim_minimal` only: `gz`, `isaac` or `mujoco` |
| `robot_name`, `robot_id` | robot, `0` | Model and namespace (`<robot_name>_<robot_id>` for a non-zero id) |
| `world_model` | `rcjo2026_arena` | World name or absolute path; an unknown name is an error |
| `world_task` | (empty) | Task whose objects are spawned into the world once it runs (a name, `<package>/<task>` or a path) |
| `world_closed` | `false` | Closed arena variant |
| `world_args` | (empty) | Gazebo only: more xacro args for the world (`name:=value ...`) |
| `robot_coords_x/y/z/Y` | `-6.0` / `1.5` / robot / `0.0` | Spawn pose |
| `headless` | `false` | Gazebo without GUI (MuJoCo has none) |
| `paused` | `false` | Gazebo only: pause once gzserver is up |
| `asset_root`, `robot_mjcf`, `robot_usd`, `spawn_only`, `wait_timeout` | | Isaac / MuJoCo assets and runner |
| `enable_viz` | (empty) | `rerun`, `rviz` or `foxglove` |
| `enable_tf_prefix` | robot | Prefix TF frames with `<robot_name>/` |

Module and sensor flags follow the same naming on every robot: `enable_mobile_base`, `enable_head`, `enable_<part>_cam_<color|depth>`, `enable_lidar`, `enable_imu`, `head_cam_type`, `enable_teleop`, `enable_moveit`. A robot declares its own in `<robot>_bringup/launch/include/robot_arguments.py`.

### Launch a Random World

Using [random_world.launch.py](launch/random_world.launch.py), you can launch a world with objects and people placed at random on its fixed furniture. The objects come from [config/object_catalog.yaml](config/object_catalog.yaml), stand on the furniture surfaces of [config/model_surfaces.yaml](config/model_surfaces.yaml), and are free bodies (they can be pushed and picked up; only furniture is static). Where they go is the `random:` block of a task (see [Place Random Objects](#place-random-objects)); the launch draws it once, writes the objects as a task and starts the world with it, in Gazebo (`world.launch.py world:=<base_world> task:=<that task>`), MuJoCo or Isaac Sim (`sim_world.launch.py simulator:=<simulator> world:=<base_world> world_task:=<that task>`).

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py
```

The main arguments are as follows.

| Argument | Description |
| --- | --- |
| `simulator` | `gz` (default), `mujoco` (mujoco_sim_server) or `isaac` (the Isaac Sim runner, started on the host first) |
| `base_world` | World layout to add objects to (a name of `config/worlds`); default: the task's world, else `rcjo2025_arena` |
| `task` | Task whose `random:` block places the objects (a name, `<package>/<task>` or a path); default: `<base_world>_random` when it exists, else every surface of the world's furniture |
| `seed` | Random seed (the same seed gives the same objects, at launch and at every reset); empty = the task's |
| `object_count` | Number of objects to place randomly, at launch and at every reset; empty = the task's `count` |
| `human_count` | Number of people on free floor: gz_human_sim in Gazebo; static models of the launch task in MuJoCo and Isaac Sim (not when attaching there) |
| `human_model` | Gazebo: gz_human_sim preset (default `person_standing`); MuJoCo / Isaac Sim: an exported model (default `owada_standing`) |
| `save_task` | Keep the objects drawn at launch as a task |
| `attach` | `true`: start no simulator, only the world reset node, against the running one (`simulator`), e.g. a robot bringup's world |
| `spawn_on_start` | With `attach:=true`: reset once at startup, so the random objects are there |
| `headless` | Gazebo: no GUI |
| `asset_root` | MuJoCo / Isaac Sim: directory holding `mjcf/` and `usd/` (empty: `export/`) |
| `output_task_name` | Name of the saved task: `config/tasks/<name>.yaml` |

Example:

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py \
    object_count:=15 \
    human_count:=3 \
    seed:=42
```

Example that saves the generated objects:

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py \
    save_task:=true \
    output_task_name:=rcjo2025_version_1
```

In this case they are saved to `config/tasks/rcjo2025_version_1.yaml`: a task for the base world whose objects each
stand on a furniture surface (`on_surface`), so they follow the furniture. The world and the task stay two files; launch
them together, in Gazebo, Isaac Sim and MuJoCo:

```sh
$ ros2 launch sobits_sim_worlds world.launch.py world:=rcjo2025_arena task:=rcjo2025_version_1
```

`scripts/generate_random_task.py --world <world> [--task <task>] --object-count 10 --seed 3 --output <file>.yaml`
writes such a task without launching anything.

### Make the Task of a GPSR Command

[scripts/generate_gpsr_task.py](scripts/generate_gpsr_task.py) writes the task a GPSR command needs in a base world:

1. The command comes from the [RoboCup@Home CommandGenerator](https://github.com/RoboCupAtHome/CommandGenerator)
   (`pip install --no-deps git+https://github.com/RoboCupAtHome/CommandGenerator`), which is given the rooms and
   furniture of the base world and the objects and categories of `config/object_catalog.yaml`. `--command "..."`
   takes your own sentence instead.
2. An LLM says which objects and people have to exist when the task starts. Any model works, through `--llm` and
   `--llm-model`: a `ChatLlmRecognition` action server (`groq_action` of `groq_ros`, `ollama_action` of `ollama_ros`,
   or any other; without `--llm` the one that is running is used), or the URL of an OpenAI-compatible endpoint
   (`http://localhost:11434/v1/chat/completions` for Ollama; llama.cpp, vLLM, Groq, OpenAI; the API key is read from
   `$LLM_API_KEY`). `--plan <file>.json` reads the answer from a file instead, and `--print-prompt` shows the question.
3. The answer is checked against the world, the objects are placed on the furniture named (free bodies standing on
   its surface, `on_surface`) and the people on free floor of their room (`static: true` models at a world pose), and
   the result is written as the task `config/tasks/<name>.yaml` (or `--output`) for `world: <base world>`.

```sh
$ python3 scripts/generate_gpsr_task.py --base-world rcjo2025_arena --name gpsr_1 --category objects \
    --llm ollama_action --llm-model qwen3:14b
command: Locate a kitchen item in the living room then take it and bring it to Charlie in the study room
$ ros2 launch sobits_sim_worlds world.launch.py world:=rcjo2025_arena task:=gpsr_1
```

People are placed as static models (`--person-model`; a world reset spawns them static in Gazebo, as their asset is in
Isaac Sim and MuJoCo). For a follow-type task, spawn a person you can drive with
`ros2 launch gz_human_sim spawn_human.launch.py enable_teleop:=true` instead.

### Reset a Random World at Runtime

`random_world.launch.py` starts the world reset node, `world_reset_node.py`
([randomization/world_reset_node.py](sobits_sim_worlds/randomization/world_reset_node.py)), for the random task. It
serves `/world_reset_node/reset_simulation` (`simulation_interfaces/srv/ResetSimulation`), so the random layout can
change without restarting the simulator or the robot:

| `scope` | What the reset node does |
| --- | --- |
| `0` (`SCOPE_DEFAULT`), `2` (`SCOPE_STATE`), `255` (`SCOPE_ALL`) | Draw the task's random objects anew on the furniture, where the simulator has it (the robot to its reset pose first, when one is configured) |
| `4` (`SCOPE_SPAWNED`) | Remove the task's objects |
| `1` (`SCOPE_TIME`) alone | `RESULT_FEATURE_UNSUPPORTED` |

The reply is `RESULT_OK` or `RESULT_OPERATION_FAILED`, with what was done in `error_message`; the node logs the names of
the models it placed or removed.

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py base_world:=rcjo2025_arena object_count:=8
$ ros2 service call /world_reset_node/reset_simulation simulation_interfaces/srv/ResetSimulation "{scope: 2}"  # a new set
$ ros2 service call /world_reset_node/reset_simulation simulation_interfaces/srv/ResetSimulation "{scope: 4}"  # none left
```

Only the task's objects move: the robot, the furniture and the base world stay. `object_count` and `seed` of the launch
hold for every reset (they are written into the task the node resets); with a `seed`, every reset draws the same set.

The same node resets any task, in Gazebo, Isaac Sim and MuJoCo: `ros2 run sobits_sim_worlds world_reset_node.py
--ros-args -p world_reset.task:=<task> -p use_sim_time:=true`. Its parameters are `world_reset.task` (a task name,
`<package>/<task>` or a path), `world_reset.backend` (`auto` by default: the simulator whose services are up; or `gz`,
`isaac`, `mujoco`), `world_reset.asset_root`, `world_reset.settle_s`,
`world_reset.max_placement_tries`, and an optional robot part (`world_reset.reset_pose.*`,
`world_reset.straighten_wheels.*`: the robot's joints to a reset pose before the objects are placed;
sobits_vla_common's `config/world_reset_<robot>.yaml` set them for the VLA stages).

> [!IMPORTANT]
> A robot bringup (`ros2 launch sobit_home_bringup sim_minimal.launch.py simulator:=gz|mujoco|isaac`) starts its world, and so does `ros2 launch sobits_sim_worlds random_world.launch.py`, so do not start both on the same simulation; add the random objects to the bringup's world with `attach:=true` (below).

> [!NOTE]
> The robot bringups' worlds already serve the simulation_interfaces services the reset node uses (Gazebo's `gzserver`, MuJoCo's `mujoco_sim_server`, the Isaac Sim runner); there, `random_world.launch.py simulator:=<gz|mujoco|isaac> attach:=true spawn_on_start:=true` adds only the reset node (and its random objects) to the running world.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- Creating a new world -->
## Creating a New World

How to create a new world.

### Write a World Layout

Furniture is a layout, `config/worlds/<world>.yaml`; the building is a shell,
`worlds/shells/<shell>.world.xacro` (walls, floor, doors, lights, physics, and anything that depends on xacro args such as the
`closed` ceiling). A new arrangement in an existing building is only a YAML file:

```yaml
shell: rcw2026_arena_infra    # worlds/shells/rcw2026_arena_infra.world.xacro
closed: false                 # optional: fix the shell's closed arg (else the launch's closed:= / world_closed)
doors: {upper: closed}        # optional: open / closed / none (no door), for all doors or per door (else the shell's default)
args: {guest: none}           # optional: defaults of ${guest} in the uris below (world_args:="guest:=..." overrides)
static:                       # furniture: part of the world when it loads, never moves
  bedroom_bed: {uri: model://rcw26_bed, pose: {x: 1.174, y: 0.644, z: 0.0, yaw: 0.0}}
articulated:                  # furniture with moving parts (a door, a tray): not frozen, anchored by its own model
  washing_machine: {uri: model://washing_machine, pose: {x: 1.375, y: -3.62, z: 0.0, yaw: 1.5708}}
```

A world holds the furniture only: `static` furniture never moves; `articulated` furniture has joints that do (the
washing machine's door and tray), and its model fixes its body to the world (a fixed joint from `world`), since a
static model's joints are frozen. A `dynamic:` key is refused: loose things (a basket, a cushion, a bag) are objects,
in the world's `<world>_objects` task. The objects a robot handles belong to a task (`config/tasks/<task>.yaml`, a
`uri` and a `pose` per object): a world reset spawns them, and a launch starts with them when it names the task:

```console
$ ros2 launch sobits_sim_worlds world.launch.py world:=precomp2025_arena task:=precomp2025_arena_objects
$ ros2 launch sobit_home_bringup sim_minimal.launch.py world_model:=rcw2026_arena world_task:=sobits_vla_common/sobit_home_can_on_table
```

A task (a name of `config/tasks/`, `<package>/<task>` for another package's `config/tasks/`, or a path) adds its
objects at their poses, in Gazebo, Isaac Sim and MuJoCo: the world file stays furniture only, and
`scripts/world_task.py` spawns the task's objects into it once the simulator runs (spawned entities, which a reset
moves or removes like any other). A task model with the name of a piece of the world's furniture replaces it (the
furniture is deleted first), free to move unless `static: true`: this is how a task makes furniture movable (a bin
the robot pushes) without another world. A task file is one task: its top-level keys are `world`,
`models`, `pool`, `pool_count`, `random` and `reference`; a file with `presets:` is refused (split it into one file per
task). `precomp2025_arena_objects`, `rcjo2025_arena_objects` and `doing_laundry_objects`
are the objects those worlds used to place themselves.

A task object can stand on a furniture surface instead of at a world pose. Its `pose` and `randomize` ranges are
then measured from the centre of that surface (`config/model_surfaces.yaml`; x / y along the furniture's axes, z
above the surface), and it follows the furniture: a reset reads where the furniture is at that moment.

```yaml
apple:
  uri: "model://ycb_013_apple"
  on_surface: {model: long_table, surface: top}   # furniture of the world; surface defaults to top
  pose: {x: 0.3, y: 0.0, z: 0.01}
  randomize: {x: [-0.05, 0.05], y: [-0.05, 0.05]}
```

A model without `on_surface` keeps a world pose. (The key is not `on`: YAML reads a bare `on` as `true`.)

A variant starts from another layout: `extends: rcw2026_arena`, `remove: [bed_cushion]`, and the models it lists replace
or add to the parent's. A uri is `model://<name>` (a model folder, or a Gazebo Fuel model by the name `config/model_assets.yaml` registers it under: `model://fuel_fridge` is `fuel://OpenRobotics/Fridge` there, and Gazebo downloads it), `simready://`, `toxsam://`, `real2sim://<name>` (AIRoA yubi-real2sim's `cup`, `plate` and `room`, built on first use by
`scripts/import_real2sim.py` from `$SOBITS_REAL2SIM_ASSETS`; nothing is re-hosted) or `primitive://<name>` (a box, cylinder
or sphere from `config/primitive_models.yaml`, written for each simulator on first use and never uploaded); one that resolves to
`none` (through `args`) is left out. A pose takes x / y / z in metres and roll / pitch / yaw in radians.

Every layout uses one of four shared shells; all of them load the same gz-sim systems, 4 ms physics, sun and floor
(`worlds/include/world_common.xacro`), and the composed world takes the layout's name:

| Shell | Building | `closed:=true` | Doors (default) |
|---|---|---|---|
| `rcjo2025_arena_infra` | RoboCup Japan Open 2025 arena, 10 x 8.1 m, 4 rooms (0.8 m walls) | 2.5 m walls, ceiling, lights | `upper`, `lower` (closed, hinged) |
| `rcw2026_arena_infra` | RoboCup@Home 2026 arena, 9 x 9 m (1.25 m walls) | 2.5 m walls, ceiling, lights | `upper`, `lower` (closed, hinged) |
| `empty_infra` | floor only (`empty`, `restaurant`) | none | none |
| `real2sim_infra` | open floor without walls or lights (`cup_floor`), with the MuJoCo solver and render settings of the real2sim run | none | none |

Another package can keep its own layouts: it registers their folder with
`ament_index_register_resource(sobits_sim_worlds_layouts CONTENT "config/worlds")`, and a bare world name is looked up
here first, then there (sobits_vla_common keeps the private data-collection layouts this way).

Check a layout with `ros2 launch sobits_sim_worlds world.launch.py world:=<world>` (Gazebo). For Isaac Sim and MuJoCo, export
its shell and models once (`export_sim_formats.py --worlds <world>`); a later layout edit needs no re-export, the launches
compose again.

### Place Random Objects

Random objects belong to a task, not to the world: `config/tasks/<task>.yaml` may have a `random:` block.
`config/tasks/<world>_random.yaml` holds the random objects of pnp_challenge, rcjo2025_arena and precomp2025_arena
(the surfaces their layouts used to list as `placement_areas`), and `random_world.launch.py` uses it by default.

Example:

```yaml
world: rcjo2025_arena
models: {...}                  # optional fixed models, as in any task (the random objects keep clear of them)
random:
  count: 15                    # an int, or [lo, hi] drawn each time
  seed: 3                      # optional: the same objects every time
  categories: [food, fruits]   # optional: default categories of config/object_catalog.yaml for every surface
  surfaces:                    # optional; default: every surface of the world's furniture
    - {model: "living_room#long_table", edge_margin: 0.08, categories: [food, snacks], weight: 2.0}
    - {model: "study_room#shelf", surface: plate1}
```

The keys of `random:` are as follows.

| Key | Description |
| --- | --- |
| `count` | Number of objects, or `[lo, hi]` drawn each time (default 15) |
| `seed` | Seed for the same objects every time (default: a new set each time) |
| `prefix` | Entity names `<prefix>_01`, `<prefix>_02`, ... (default `random`) |
| `categories` | Categories of `config/object_catalog.yaml` allowed; all if unspecified |
| `edge_margin` | Safety margin [m] excluded from the surface edges (default 0.05) |
| `gap` | Free space [m] kept between two objects, on top of their radii (default 0.01) |
| `max_height` | Without `surfaces`: surfaces higher than this above the floor [m] are left out (default 1.6) |
| `surfaces` | The surfaces to use (below); default: every surface of every model of the world |

An entry of `surfaces` takes `model` (a model of the world layout), `surface` (a surface of that model in
`config/model_surfaces.yaml`; default `top`, else its highest), and `edge_margin`, `gap`, `categories` (override the
block's), `weight` (relative chance that an object goes there, default 1) and `max_objects`. Without `surfaces`, a model
marked `objects: false` in `config/model_surfaces.yaml` (chairs, sofas, beds, the trash box) is left out; a task that
names it in `surfaces` uses it. An unknown key or category, a model the world does not have or a surface the model does
not have is an error.

The block is drawn into objects that each stand on a surface (`on_surface`, pose from the surface centre): once when a
launch names the task (`world.launch.py task:=`), and again at every world reset (`SceneResetter`: a new set each
reset, the same set with a `seed`; the previous random objects are removed or moved, on the furniture where the
simulator has it).

Where things can stand and what can be placed are two files, shared by the random objects and the GPSR tasks:

- **[config/model_surfaces.yaml](config/model_surfaces.yaml)**: for each furniture model, its surfaces as rectangles
  in the model frame (`center`, `size`, `z`, and the `clearance` above a shelf board), and `objects: false` for a
  model random objects only go on when a task names it (written by hand; a rescan keeps it). The world only places the
  model, so a surface follows furniture that is moved or turned. `python3 scripts/measure_models.py surfaces
  <model> --write` finds them from the model's collisions (flat, upward, free rectangles that are flat in the
  visual too; needs `trimesh`, and `pycollada` for DAE meshes). Nothing is written by hand: a model without a
  surface (a person, a plant, a TV) comes out as `surfaces: {}`.
- **[config/object_catalog.yaml](config/object_catalog.yaml)**: every object that may be placed (the YCB set, and any
  other `model://`, `fuel://`, `primitive://`, `simready://` or `toxsam://` object: one line each), with its `category`
  (written by hand, never guessed from the name: the RoboCup@Home object classes drinks, toys, fruits, snacks,
  dishes, food, cleaning_supplies, fabrics, plus tools), its
  `radius` and its bounding box `size`. `python3 scripts/measure_models.py objects --write` measures radius and size
  and adds new `ycb_*` models with category `TODO`.

Two objects are clear of each other when their centres are at least `radius + radius + gap` apart: the same rule
the world reset (`SceneResetter`, `radius` of a task's model) uses (`sobits_sim_worlds/randomization/clearance.py`).
A task's model may leave `radius` out: it is then the catalogue's one for its uri (0 for an object that is not listed).
An object stays inside its surface, only goes on a surface its bounding box fits on, and only on a shelf board
with enough clearance for its height.
`scripts/check_model_assets.py` fails when an object has no category, a `ycb_*` model is not in the catalogue, a
static model of a layout is not in `model_surfaces.yaml`, or a task has a bad `random:` block or names (`on_surface`,
`surfaces`) a model its world does not have or a surface that model does not have.

### Use the Random-Generation Launch

Launch with a base world; its `<world>_random` task is used when it exists, `task:=` names another one, and without
either every default surface of the world's furniture is used.

```sh
$ ros2 launch sobits_sim_worlds random_world.launch.py \
    base_world:=rcjo2025_arena \
    object_count:=20 \
    human_count:=2
```

Human models are automatically sampled from the free floor inside the walls and placed so they do not overlap furniture.
People of a GPSR task are likewise placed around the target room while avoiding collisions.


<!-- Worlds and furniture models -->
## Worlds and Furniture Models

Shells live in [worlds/shells/](worlds/shells/), layouts in [config/worlds/](config/worlds/) and furniture models in
[models/](models/). A layout can be launched directly (fixed furniture) or fed to the random-placement launch as a base
world; [worlds/](worlds/) keeps only the shells and their shared macros (random objects you save are a task). The models fall into two families:

- **Legacy / shared models** (unprefixed) such as `dining_table`, `shelf`, `kachaka_shelf`,
  plus `wrc_long_table`, `wrc_tall_table` from `tmc_wrs_gz_worlds` — used by the older arenas and by
  the random-placement system.
- **Real-furniture GLB models** (`rcw26_*`) — embedded-texture GLB meshes scaled to
  real-world dimensions, described below.

### Supported Furniture List

Every furniture model the layouts place is listed in [config/model_surfaces.yaml](config/model_surfaces.yaml) with
the surfaces objects can stand on, for example:

- `wrc_long_table`, `wrc_tall_table`, `dining_table`, `rcw26_laundry_desk`, `rcw26_side_table`: `top`
- `shelf`: `plate1`, `plate2`, `plate3`, `top`
- `book_shelf`: `slit1` to `slit3` (and `slit1_2` to `slit3_2` behind the middle board), `top`
- `rcw26_shelf`: `level1` to `level6`, `top`
- `kachaka_shelf`: `level1`, `level2`, `top`

Notes:

- People, plants, bins and the TV come out with no surface (`surfaces: {}`); chairs, sofas and beds have their seat or mattress.
- Some mesh furniture such as the sofa and bed of `aws_small_house_world` (`aws_robomaker_residential_SofaB_01`, `aws_robomaker_residential_Bed_01`) and `kachaka_shelf` use a conservative internal footprint for human spawning.


### Adding a New GLB Furniture Model

The source GLBs live in `real_furniture/` (untracked). To add one:

1. **Fix the GLB so it renders in Gazebo ogre2.** Raw GLBs from the source set are broken
   three ways and must all be fixed (edit in place with `pygltflib`, **not** `trimesh`,
   which rescales the geometry to a cube):
   - Add per-vertex **`NORMAL`** — without normals there is no lighting and the mesh
     renders **black**.
   - Set **`metallicFactor = 0`** — a fully-metallic surface with no environment map
     renders **black**.
   - Add a texture **sampler** (and strip `baseColorFactor` / `emissiveFactor` /
     `alphaMode`, set `doubleSided=true`) — without a sampler the texture is not bound and
     the mesh renders **white**.
2. Package it as `models/rcw26_<name>/` with `model.config`, `model.sdf`, and
   `meshes/<name>.glb`. GLBs are **Y-up** and unit-normalized, so `model.sdf` applies
   `roll=1.5708` (Y-up -> Z-up) and a uniform `<scale> = target_height / GLB_Y_extent`,
   with the collision/visual raised by `height/2` to rest on the floor.
3. Place it in a layout with `uri: model://rcw26_<name>`.

> [!NOTE]
> The floor is the same in every simulator and comes from `worlds/include/world_common.xacro`: one collision plane
> (`ground_plane`, nothing to see) carries the robots and objects. What the floor looks like is each shell's own, and
> visual only, with no collision and no friction: the arena shells call `<xacro:wood_floor/>` (`worlds/include/wood_floor.xacro`) (the `floor_plane_*`
> tiles), `empty_infra` shows no floor. Its friction is set there and nowhere else (`floor_mu`, `floor_mu2`: 1.0, the
> same in every simulator), and a contact with the floor gets the lower of the floor's and the other surface's
> friction everywhere: Gazebo's own rule, a floor material with combine mode `min` in Isaac Sim, contact priorities in
> MuJoCo (floor 1, a collider below the floor's friction 2). Both converters cap friction at 1.0. A collider with no
> friction of its own gets 1.0 in every simulator (the Isaac Sim runner binds that default to the physics scene).
> Do not give a floor mesh or tile a collision. A tile's
> material needs its `<diffuse>` term (a bare `<plane>` + `albedo_map` renders black).

> [!NOTE]
> The sky colour is one value too: `world_common.xacro`'s `sky` (`0.3 0.55 0.85`, a clear blue), written as the SDF's
> `<scene><background>`. Gazebo draws it as the background, and the export copies it to MuJoCo (a flat skybox) and
> Isaac Sim (the colour of the sky dome light). The lights are each shell's own: `<xacro:sun/>`
> (`worlds/include/sun.xacro`), plus the ceiling lights of a closed arena.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- Milestones -->
## Exporting to USD (Isaac Sim) and MJCF (MuJoCo)

[scripts/export_sim_formats.py](scripts/export_sim_formats.py) expands each layout's shell
(`closed:=false|true`) to SDF, then runs `sdf2usd` ([gz-usd](https://github.com/TeamSOBITS/gz-usd), TeamSOBITS fork) and
`sdf2mjcf` ([gz-mujoco](https://github.com/TeamSOBITS/gz-mujoco)) on it and on every model the layouts
place, with this package's `models/`, `tmc_wrs_gz_worlds/models` and `gz_human_sim/models` as resource paths, and composes
the worlds. Fuel models a layout places are converted from the Fuel cache as `fuel_<name>` (registered with
`source: fuel` and their `uri` in `config/model_assets.yaml`). Failures do not stop the run; a summary table is printed and the exit code is non-zero
if any target failed.

```bash
USD_PATH=/opt/openusd-25.05 SDF2USD_BIN=<path>/gz-usd/build-2505/bin/sdf2usd \
SDF2MJCF_BIN=~/venvs/sdf2mjcf/bin/sdf2mjcf \
python3 scripts/export_sim_formats.py --closed both --models --out export
```

The driver warns when a converter binary is older than the last source commit of its repository: a stale gz-usd
build writes friction 1 / restitution 1 physics materials (bouncing objects in Isaac Sim) instead of the SDF's ODE
`mu` (clamped to 0.5) and `<bounce>`.

Use `--dry-run` to only expand the xacro and print the converter commands (`--help` lists
everything). Narrow the export with:

```bash
... export_sim_formats.py --formats usd                   # USD only (or --formats mjcf)
... export_sim_formats.py --worlds rcw2026_arena          # one world
... export_sim_formats.py --no-worlds --models rcw26_shelf rcw26_door   # two models only
```

`--models` without names exports every model; unknown names are an error.
Conversions run in parallel (`--jobs N`, default up to 4), except the world USDs, which run one at a time because they
all write the shared `usd/materials/`.

```
export/layouts/<world>.yaml                 the world's layout, flat (extends resolved)
export/sdf/shells/<shell>[_closed].sdf      expanded shell SDF
export/usd/shells/<shell>[_closed].usda     (+ shells/materials/ textures)
export/mjcf/shells/<shell>[_closed]/<shell>[_closed].xml   (+ assets/)
export/usd/models/<m>/<m>.usda, export/mjcf/models/<m>/<m>.xml   (the models the layouts place, and --models)
export/sdf/<world>[_closed].sdf             composed worlds (worldgen/compose.py; the launches compose them too)
export/usd/<world>[_closed].usda
export/mjcf/<world>[_closed]/<world>.xml
```

The layout (and the dataset id) is defined once in `sobits_sim_worlds/assets/layout.py` (standard library only), which the export,
import, publish and download scripts share.

After conversion the driver applies `scripts/postprocess_usd.py` to the USDs it wrote when `pxr` is importable
(`import_robot_assets.py` does the same for a robot it imports); otherwise run it yourself with the IsaacLab venv. It authors `physxArticulation:sleepThreshold = 0` on every
articulation root (doors): PhysX 110.3 / Isaac Sim 6.1 freezes the GPU articulation solver when an
articulation falls asleep while a tensor-API view (ros2_control, IMU, Isaac Lab) exists, see
`urdf2usd_ros/docs/isaac_gpu_articulation_sleep_stall.md`. `validate_usd.py` fails on roots without it.

Validate with `scripts/validate_usd.py export/usd` (IsaacLab venv: pxr, optional Newton
load) and `scripts/validate_mjcf.py export/mjcf` (MuJoCo load, stepping, renders).

**Sharing the assets.** `export/` is not tracked in git (`.gitignore`). Download the
published assets instead of regenerating them, and publish again after regenerating:

```bash
python3 scripts/download_sim_assets.py --formats usd --worlds rcw2026_arena --models rcw26_shelf
python3 scripts/publish_sim_assets.py --tag v1      # needs HF_TOKEN or `hf auth login`; --dry-run lists files
```

Both default to the dataset `team-sobits/sobits_sim_assets` (`--repo-id`). Worlds are layouts (ADR 0006): the publish
uploads each tracked layout (`export/layouts/<world>.yaml`) with its shells and the models it places, the models
`config/model_assets.yaml` marks public and the robots with an `export/robots/<robot>.json` (never backups or
`scene_*.xml`), and no composed worlds; files the dataset does not have yet are marked NEW and need `--allow-new`,
and `--prune` deletes dataset files no longer exported. The download fetches the layouts, then their shells and
models, and composes the worlds into `export/` (the paths above). `rcw2026_hri` and `restaurant` are not published
(`UNPUBLISHED_WORLDS`).
The data-collection world (`rcjo2026_data_collection`, `PRIVATE_WORLDS` in
`sobits_sim_worlds/assets/layout.py`) is only for the private dataset: `publish_sim_assets.py --private-worlds`
uploads its layout, shells and private models to `team-sobits/sobits_sim_assets_private`.

**Models.** The model folders (`models/<model>/`: SDF, config, meshes, textures) are not in git; they are
on Hugging Face, public models in `team-sobits/sobits_sim_assets`, private ones (scans of people, models
of unclear licence) in `team-sobits/sobits_sim_assets_private`, as `config/model_assets.yaml` says. The
worlds and their xacro macros (`worlds/include/`) stay in git. After cloning, before `colcon build`:

```bash
python3 scripts/download_models.py          # private models need team-sobits access (hf auth login)
python3 scripts/download_models.py --public-only   # without team-sobits access
```

Without access the private models are skipped with a warning (exit status 0); only `rcw2026_hri` and
`restaurant` include them, and Gazebo loads those worlds without the missing people and chair.

A new or changed model: add or update its entry in `config/model_assets.yaml` (source, author, licence,
url/title for third-party models, visibility), check with `python3 scripts/check_model_assets.py
--publishable`, then `python3 scripts/publish_models.py` (`--dry-run` first). Each repo gets a
`models_attribution.md` generated from the manifest. Publishing copies the dataset card [docs/hf_dataset_card.md](docs/hf_dataset_card.md) to
`export/README.md` and writes
`export/MANIFEST.json` (date, git SHAs, driver command, counts, size) and skips `_renders/` and logs.
Download narrows by `--formats usd,mjcf,sdf`, `--worlds`, `--models`, takes `--revision`
(branch or tag) and `--force`, and needs no token for public repos.

**Robot assets.** The dataset also hosts per-robot assets generated by
[urdf2usd_ros](https://github.com/TeamSOBITS/urdf2usd_ros) (USD) and `scripts/usd2mjcf.py` (MJCF) from the robot
description repos. `import_robot_assets.py` copies them to `export/usd/robots/<robot>/` (with `<robot>_ros2_control.yaml`, the
controller_manager config of the USD's `ROS2_Control` graph) and
`export/mjcf/robots/<robot>/` and writes `export/robots/<robot>.json` (description commit, descriptor sha256,
urdf2usd_ros commit, Isaac Sim version, date). Publishing adds them to `MANIFEST.json` (`robots`); `--robots`
narrows both publish and download.

**End effectors.** Robots with exchangeable end effectors (urdf2usd_ros `export_end_effectors.py`) are exported without
them, and each end effector alone per mount side; `import_robot_assets.py` copies those to
`export/usd|mjcf/end_effectors/<type>_<side>/` and the robot's `<robot>.manifest.json` (its flange per mount and
type) next to both robot files. At launch `end_effectors.py` attaches the ones the bringup's `end_effectors(context)`
names (e.g. SOBIT HOME's `hand_left_type`) and writes `<fmt>/robots/<robot>/composed/<combination>/`: in MJCF the
end effector's bodies under the flange body, in USD a layer referencing robot and end effectors with a fixed joint
and the merged controller YAML. Exchangeable sensors (urdf2usd_ros `sensor_mounts`, e.g. SOBIT HOME's
`head_cam_type`) are composed the same way from `end_effectors/<type>_<mount>/`; a sensor module without a body is
referenced under its parent link without a joint. Gazebo builds the same robot from the xacro.

```bash
python3 scripts/import_robot_assets.py --robot sobit_home     # urdf2usd_ros/output -> export/ + robots/<robot>.json
python3 scripts/publish_sim_assets.py --dry-run --robots sobit_home --formats usd,mjcf
python3 scripts/download_sim_assets.py --formats usd,mjcf --robots sobit_home
```

**Known limitations**
- MuJoCo: collision meshes are split into convex parts with CoACD (default; `--no-convex-decomposition` gives single hulls, `--coacd-threshold F` tunes it), and every
  collision hull keeps at most 64 vertices (`--max-hull-vertices N`, 0 for no limit; larger hulls let objects sink into them in MuJoCo); plugins
  are dropped, so doors (`JointPositionController`) are not driven; only diffuse textures
  are exported.
- Isaac Sim: lights are scaled x1000 / x30000 to match Gazebo brightness; metalness 0.5
  is treated as unset.

**Inertia warning.** Before converting, the driver prints
`WARNING: <model> link <link>: mass without <inertia>; identity tensor assumed` for every
non-static link that has a `<mass>` but no `<inertia>` (sdformat then uses 1 kg m^2 per
axis, which is unrealistic in Gazebo, Isaac and MuJoCo alike), and a similar warning for
links without any `<inertial>`. `scripts/check_model_assets.py` fails on such a link in
`models/` (and on an inertia no body can have), and warns when an inertia or centre of mass is
far from the link's collision geometry; static models and links fixed to the world are skipped.
Fix with `scripts/fix_model_inertia.py <model>... --backup <dir outside models/>`, which writes
the centre of mass and inertia of the collisions at the link's mass into `model.sdf` (or
`--static`), then note it under `changes` in `config/model_assets.yaml` and republish.
Mesh collisions are read with `trimesh` (`pycollada` for `.dae`), e.g. from the SimReady venv.

### Tool environments

The export tools are not needed to run the worlds and use four Python environments and two converters; the pip packages are listed in
[requirements-tools.txt](requirements-tools.txt).

| Environment | Scripts | Needs |
| ------------- | ------------- | ------------- |
| ROS python | `export_sim_formats.py`, `download_sim_assets.py`, `publish_sim_assets.py` | ROS Jazzy + `xacro`; `huggingface_hub` for download/publish |
| IsaacLab venv | `postprocess_usd.py`, `validate_usd.py`, `import_robot_assets.py` (and the urdf2usd_ros Isaac runner) | `pxr` (Isaac Sim 6.1); optional `newton`, `warp-lang` |
| any venv with MuJoCo | `validate_mjcf.py` | `mujoco`, `numpy`, `imageio` |
| converters | `export_sim_formats.py` | `sdf2usd` (gz-usd, `SDF2USD_BIN`), `sdf2mjcf` (gz-mujoco with CoACD, `SDF2MJCF_BIN`) |
| SimReady venv | `import_simready.py` (also run by `SceneClient` / the MuJoCo world composer on first use), `import_toxsam.py` (also run on first use of a `toxsam://` uri; needs `trimesh`, `coacd`; `SOBITS_TOXSAM_PYTHON`, converters `sdf2usd` / `sdf2mjcf`) | `usd-core`, `numpy`, `scipy`, `mujoco`, `huggingface_hub`; `SOBITS_SIMREADY_PYTHON` (default `~/venvs/simready/bin/python`); converters `usd2sdf` (gz-usd, `USD2SDF_BIN`, `USD_PATH`) and `sdf2mjcf` (`SDF2MJCF_BIN`) |

## NVIDIA SimReady Assets

Household props from [nvidia/simready-assets](https://huggingface.co/datasets/nvidia/simready-assets) (CC-BY-4.0)
can be used in all three simulators by naming them `simready://<asset>` (`simready://<asset>@<revision>` pins
another dataset revision) wherever a scene or a `SceneClient.spawn` takes a uri
([ADR 0004](docs/adr/0004-simready-assets.md)). An asset is downloaded on first use at the pinned revision into
`export/simready/` (`SOBITS_SIMREADY_ROOT`), which is never published, and converted there:

| Simulator | File | How |
| ------------- | ------------- | ------------- |
| Isaac Sim | `<asset>/<asset>.usda` | references the package with its PhysX variant enabled |
| Gazebo | `<asset>/model.sdf` | one link, converted by gz-usd `usd2sdf`; spawned from the file |
| MuJoCo | `<asset>/<asset>.xml` | one free body, converted from `model.sdf` by `sdf2mjcf`; spawned through `mujoco_sim_server` (`SceneClient`) |

An asset's pose is its rigid body frame in every simulator (SimReady puts that body a few cm above the asset's
bottom for some assets: see `body_offset` in `<asset>/simready.json`). Mass and friction come from the package.
Its centre of mass and inertia are checked against the collider: a value pinned in `config/simready_assets.yaml`
(`inertia:`), or the collider's when the package's is impossible or far off, goes to all three simulators (the mug,
bowl and mustard bottle author impossible values; `inertia` in `simready.json` shows the check). Gazebo builds convex-decomposition colliders (`physics:approximation`), MuJoCo
gets CoACD hulls from `sdf2mjcf --convex-decomposition`. `usd2sdf` needs the TeamSOBITS gz-usd fork
(rigid body fixes, branch `main`); a missing or failing converter marks the asset failed for that simulator.

```sh
# one-time importer venv (in the ROS container)
$ python3 -m venv ~/venvs/simready && ~/venvs/simready/bin/pip install usd-core numpy scipy mujoco huggingface_hub
# converters (also needed when SceneClient or the MuJoCo world composer import an asset on first use)
$ export USD_PATH=/opt/openusd-25.05 USD2SDF_BIN=<colcon_ws>/src/gz-usd/build-2505/bin/usd2sdf \
         SDF2MJCF_BIN=~/venvs/sdf2mjcf/bin/sdf2mjcf
# pre-fetch (optional; offline machines)
$ ~/venvs/simready/bin/python scripts/import_simready.py dishware_mug_a01 kitchenware_tray_a01
```

`config/tasks/simready_demo.yaml` puts five of them on the laundry desk of `rcw2026_arena`. Every asset a scene
uses needs a credit entry in `config/simready_assets.yaml` (`check_model_assets.py` checks it); an asset that does
not convert for a simulator is listed there with fewer `simulators` (`simready.json` says why).

## ToxSam Models

[ToxSam/open-source-3D-assets](https://github.com/ToxSam/open-source-3D-assets) indexes about 1000 CC0 GLB props
(Polygonal Mind). Like SimReady assets, they are used on demand and never uploaded to our Hugging Face datasets
([ADR 0005](docs/adr/0005-toxsam-importer.md)): a scene or `SceneClient.spawn` names `toxsam://<name>`, and
`<name>` is a recipe in `config/toxsam_assets.yaml` (ToxSam collection and asset at a pinned commit, real size, mass,
attribution). On first use [scripts/import_toxsam.py](scripts/import_toxsam.py) builds it into
`<asset root>/toxsam/<name>/`:

| Simulator | File | Made by |
|---|---|---|
| Gazebo | `model.sdf` (+ `meshes/`) | the importer: the GLB unchanged with a scale, origin at the bottom centre, CoACD convex collision parts (at most 16, 64 vertices each, with normals), inertia from them |
| Isaac Sim | `<name>.usda` | `sdf2usd` (`SDF2USD_BIN`, `USD_PATH`) from `model.sdf` |
| MuJoCo | `<name>.xml` | `sdf2mjcf` (`SDF2MJCF_BIN`) from `model.sdf`; spawned through `mujoco_sim_server` (`SceneClient`) |

`toxsam.json` records the recipe and the status per simulator; the model is rebuilt when its recipe changes.

```sh
# in the SimReady venv (numpy, scipy, trimesh, coacd, mujoco)
$ ~/venvs/simready/bin/python scripts/import_toxsam.py --list avatar-show
# add a recipe (checks the size against the asset's type; confirmed: false until reviewed)
$ ~/venvs/simready/bin/python scripts/import_toxsam.py --add avatar-show CoffeeMug --name toxsam_coffee_mug \
      --height 0.095 --mass 0.3
# pre-build (optional; SceneClient and the MuJoCo world composer build on first use)
$ ~/venvs/simready/bin/python scripts/import_toxsam.py toxsam_coffee_mug
```

`check_model_assets.py` checks the recipes and fails when a scene uses a `toxsam://` name without a confirmed one.
`config/tasks/toxsam_demo.yaml` puts the five confirmed models (`toxsam_coffee_mug`, `toxsam_jar`, `toxsam_book`,
`toxsam_paper_ball`, `toxsam_desk_bin`) on the laundry desk of `rcw2026_arena`.

## Isaac Sim

Isaac Sim 6.1 runs on the host, not in the ROS container. The container drives it through the
`simulation_interfaces` services of the `isaacsim.ros2.sim_control` extension. Nothing from Isaac is installed in the container.

### Host Prerequisites

- Isaac Sim 6.1 (pip) in the IsaacLab uv venv `~/Documents/IsaacLab/.venv`, and `uv` on `PATH`.
- Once, install the Jazzy position/velocity controller plugins that Isaac does not bundle into `~/.cache/urdf2usd_ros/ros2_jazzy_extra`
  (`<src>` is the workspace `src` directory):
  ```sh
  $ cd ~/Documents/IsaacLab && uv run --no-sync python <src>/urdf2usd_ros/scripts/fetch_ros2_controllers.py
  ```
- Link the workspace so the asset paths sent by the container (`~/colcon_ws/src/sobits_sim_worlds/export/...`) also resolve on the host:
  ```sh
  $ ln -s ~/docker_containers/jazzy_sobit_home_2_moveit_ws ~/colcon_ws
  ```
  Alternatively, pass `asset_root:=<host path to export>` to the launch file.
- Assets from `scripts/download_sim_assets.py` (v0.4.0 or later for Isaac) or a local export.

### Start the Runner

The runner lives in [urdf2usd_ros](https://github.com/TeamSOBITS/urdf2usd_ros) (`scripts/isaac_sim.sh`, see its README section *Isaac Sim runner*): it runs in Isaac Sim's Python on the host, not in the ROS 2 container, and shares urdf2usd_ros' export code, so it lives there rather than in this package. Start it on the host and leave it running:

```sh
$ <src>/urdf2usd_ros/scripts/isaac_sim.sh --headless
```

### Service Cheat-Sheet

Run in the container as `ros2 run sobits_sim_worlds isaac_sim_control.py <command>`.
Exit codes: 0 ok, 1 service error, 2 service unavailable. Every command accepts `--timeout S`.

| Command | Description |
| --- | --- |
| `wait` | Wait until the simulator answers. |
| `state {play,pause,stop}` | Set the simulation state. |
| `load-world URI [--if-different]` | Load a USD world (stops the sim first). `--if-different` skips it when the same world is already loaded. |
| `spawn NAME URI [--pose X Y Z YAW] [--namespace NS] [--allow-renaming] [--replace [--stop]]` | Spawn a USD entity at prim `/NAME`. `--replace` deletes an existing `NAME` first (`--stop`: stop the sim before that). |
| `delete NAME [--ignore-missing] [--stop]` | Delete the entity at `/NAME` (`--stop`: stop the sim first). |
| `graphs-off [PATTERN ...]` | Sensor graphs (`ROS2_Lidar_lidar_back`) or single helper nodes (`ROS2_Camera_head_camera/HelperDepth`) the runner deactivates on every robot spawned afterwards; no argument re-enables all. `sim_minimal.launch.py simulator:=isaac` derives it from its `enable_*` flags. |
| `bringup NAME URI [--pose X Y Z YAW] [--namespace NS] [--allow-renaming] [--world URI] [--graphs-off PATTERN ...] [--wait-timeout S] [--no-spawn]` | The whole robot bringup in one process: `wait`, `load-world` (without `--world`: `state stop`), `graphs-off`, `spawn` (not with `--no-spawn`: the robot launch spawns its entities itself, as the floating rigs do), `state play`; an error names the failed step. `sim_minimal.launch.py simulator:=isaac` runs this, which saves about 4 s of process and DDS start-up against one call per step. |
| `reset` | Remove only service-spawned entities. |
| `entities [--filter REGEX]` | List entity prim paths, filtered by a regex on the prim path. |

`delete` and `reset` do not tear a robot down cleanly: its sensor writers and in-process controller_manager outlive the prim and keep re-authoring it, so a respawn under the same name fails. Reload the world instead (`sim_minimal.launch.py simulator:=isaac` does).

For the robot bringup command, see [Run on Isaac Sim](https://github.com/TeamSOBITS/sobit_home/tree/jazzy-devel#run-on-isaac-sim) in the sobit_home README.

## Milestones

- [x] Random YCB placement on top of fixed furniture
- [x] Human-model spawning via `gz_human_sim`
- [x] One world source for Gazebo, Isaac Sim and MuJoCo; runtime scene control through simulation_interfaces
- [x] Worlds as shells plus YAML layouts, composed at load (ADR 0006)
- [ ] GUI-based furniture placement editing

See the [Issues page][issues-url] to check current bugs and feature requests.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- References -->
## References

* [ROS Jazzy](https://docs.ros.org/en/jazzy/)
* [WRS Gazebo (tmc_wrs_gz)](https://github.com/TeamSOBITS/tmc_wrs_gz)
* [AWS Small House World](https://github.com/TeamSOBITS/aws_small_house_world)


[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/sobits_sim_worlds/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/sobits_sim_worlds/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/sobits_sim_worlds/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/sobits_sim_worlds/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/sobits_sim_worlds.svg?style=for-the-badge
[license-url]: LICENSE
