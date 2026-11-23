"""Gazebo model helpers through the gz CLI: get a model pose, spawn and remove models."""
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


def spawn_model(model_type: str, new_model_name: str, pose: Pose) -> None:
    req_string = (
        f'name: "{new_model_name}" '
        f'sdf_filename: "model://{model_type}" '
        f"pose {{ "
        f"  position {{ "
        f"    x: {pose.position.x} "
        f"    y: {pose.position.y} "
        f"    z: {pose.position.z} "
        f"  }} "
        f"  orientation {{ "
        f"    x: {pose.orientation.x} "
        f"    y: {pose.orientation.y} "
        f"    z: {pose.orientation.z} "
        f"    w: {pose.orientation.w} "
        f"  }} "
        f"}}"
    )

    command = [
        "gz",        "service",
        "-s",        "/world/rcw2026_arena/create",
        "--reqtype", "gz.msgs.EntityFactory",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "2000",
        "--req",     req_string,
    ]

    subprocess.run(command, capture_output=True, text=True, check=True)


def remove_model(target: str) -> None:
    req_string = f'name: "{target}" ' f"type: MODEL"

    command = [
        "gz",
        "service",
        "-s",
        "/world/rcw2026_arena/remove",
        "--reqtype",
        "gz.msgs.Entity",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "2000",
        "--req",
        req_string,
    ]

    result = subprocess.run(
        command, capture_output=True, text=True, check=True
    )
    print(f"Successfully removed model: {target}")
