"""Gazebo model helpers through the gz CLI: get a model pose, spawn and remove models.

They act on the running Gazebo world; world=None finds it from its /world/<name>/create service.
"""
import math
import re
import subprocess

from geometry_msgs.msg import Pose


def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """(x, y, z, w) of the roll-pitch-yaw rotation (radians, fixed XYZ axes as in SDF)."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def current_world() -> str:
    """Name of the running Gazebo world, read from its /world/<name>/create service."""
    services = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True, check=True).stdout
    worlds = sorted(set(re.findall(r"^/world/([^/\s]+)/create$", services, re.M)))
    if len(worlds) != 1:
        raise RuntimeError(f"expected one running Gazebo world, found {worlds or 'none'}; give the world name (--world)")
    return worlds[0]


def get_model_pose_raw(target: str) -> list[float]:
    """Run the Gazebo command and return the six raw values [x, y, z, r, p, y]."""
    # Build the Gazebo command to run.
    command = ["gz", "model", "-m", target, "-p"]

    # Run the command and capture standard output.
    result = subprocess.run(
        command, capture_output=True, text=True, check=True
    )
    output = result.stdout

    # Extract all lines in the form [number number number] using a regular expression.
    # [-?0-9.]+ matches a sequence of minus signs, digits, and periods (i.e., a real number).
    numbers = re.findall(r"\[\s*([-?0-9.]+)\s+([-?0-9.]+)\s+([-?0-9.]+)\s*\]", output)

    if len(numbers) < 2:
        raise RuntimeError(
            f"Could not parse position and orientation data for model '{target}'."
        )

    # The first match is XYZ; the second is RPY (in radians).
    xyz = [float(n) for n in numbers[0]]
    rpy = [float(n) for n in numbers[1]]

    return xyz + rpy


def get_model_pose(target: str) -> Pose:
    # Call the shared command execution and parsing routine.
    xyzrpy = get_model_pose_raw(target)

    # Create a Pose object.
    pose = Pose()

    # 1. Assign the position.
    pose.position.x = xyzrpy[0]
    pose.position.y = xyzrpy[1]
    pose.position.z = xyzrpy[2]

    # 2. Calculate and assign the orientation.
    # Convert the retrieved RPY angles (in radians) to a quaternion.

    (pose.orientation.x, pose.orientation.y,
     pose.orientation.z, pose.orientation.w) = quaternion_from_euler(*xyzrpy[3:6])

    return pose


def _world_service(world: str | None, service: str, reqtype: str, req: str) -> None:
    """Call /world/<world>/<service> (gz.msgs.Boolean reply); raise unless Gazebo answers true.

    gz service exits 0 even when the call times out (e.g. a wrong world name), so the reply is checked.
    """
    world = world or current_world()
    result = subprocess.run(
        ["gz", "service", "-s", f"/world/{world}/{service}", "--reqtype", reqtype,
         "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", req],
        capture_output=True, text=True, check=True)
    if "data: true" not in result.stdout:
        reply = (result.stdout + result.stderr).strip() or "no reply"
        raise RuntimeError(f"/world/{world}/{service} failed: {reply}")


def spawn_model(model_type: str, new_model_name: str, pose: Pose, world: str | None = None) -> None:
    p, q = pose.position, pose.orientation
    _world_service(world, "create", "gz.msgs.EntityFactory",
                   f'name: "{new_model_name}" sdf_filename: "model://{model_type}" '
                   f"pose {{ position {{ x: {p.x} y: {p.y} z: {p.z} }} "
                   f"orientation {{ x: {q.x} y: {q.y} z: {q.z} w: {q.w} }} }}")


def remove_model(target: str, world: str | None = None) -> None:
    _world_service(world, "remove", "gz.msgs.Entity", f'name: "{target}" type: MODEL')
    print(f"Successfully removed model: {target}")
