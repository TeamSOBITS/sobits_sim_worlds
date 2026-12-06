#!/usr/bin/env python3
"""Command line of sobits_sim_worlds.sim_control.gz_cli.spawn_model."""
import subprocess
import sys
from pathlib import Path

from geometry_msgs.msg import Pose

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.sim_control.gz_cli import quaternion_from_euler, spawn_model  # noqa: E402


if __name__ == "__main__":
    import argparse
    import math


    parser = argparse.ArgumentParser(
        description="Spawn a model in the specified Gazebo world (supports 3-axis rotation)"
    )

    parser.add_argument(
        "--model-id",
        "-i",
        required=True,
        type=str,
        help="SDF model ID (e.g., person_sitting)",
    )
    parser.add_argument(
        "--model-name",
        "-n",
        required=True,
        type=str,
        help="Unique instance name for the spawned model (e.g., customer_1)",
    )
    parser.add_argument(
        "--x", type=float, default=0.0, help="X coordinate of the spawn position (default: 0.0)"
    )
    parser.add_argument(
        "--y", type=float, default=0.0, help="Y coordinate of the spawn position (default: 0.0)"
    )
    parser.add_argument(
        "--z", type=float, default=0.0, help="Z coordinate of the spawn position (default: 0.0)"
    )

    parser.add_argument(
        "--roll",
        "-R",
        type=float,
        default=0.0,
        help="Rotation around the X axis in degrees (default: 0.0)",
    )
    parser.add_argument(
        "--pitch",
        "-P",
        type=float,
        default=0.0,
        help="Rotation around the Y axis in degrees (default: 0.0)",
    )
    parser.add_argument(
        "--yaw",
        "-Y",
        type=float,
        default=0.0,
        help="Rotation around the Z axis in degrees (default: 0.0)",
    )

    parser.add_argument(
        "--world",
        "-w",
        default=None,
        help="Gazebo world name (default: the running world)",
    )

    args = parser.parse_args()

    target_pose = Pose()

    target_pose.position.x = args.x
    target_pose.position.y = args.y
    target_pose.position.z = args.z

    roll_rad = math.radians(args.roll)
    pitch_rad = math.radians(args.pitch)
    yaw_rad = math.radians(args.yaw)

    qx, qy, qz, qw = quaternion_from_euler(roll_rad, pitch_rad, yaw_rad)

    target_pose.orientation.x = qx
    target_pose.orientation.y = qy
    target_pose.orientation.z = qz
    target_pose.orientation.w = qw

    try:
        spawn_model(
            model_type=args.model_id,
            new_model_name=args.model_name,
            pose=target_pose,
            world=args.world,
        )
    except subprocess.CalledProcessError as e:
        sys.exit(f"Error executing Gazebo service: {e.stderr}")
    except RuntimeError as e:
        sys.exit(f"Error: {e}")
