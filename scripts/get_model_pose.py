#!/usr/bin/env python3
"""Command line of sobits_sim_worlds.sim_control.gz_cli.get_model_pose."""
import subprocess
import sys
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.sim_control.gz_cli import get_model_pose  # noqa: E402


if __name__ == "__main__":
    import argparse

    # Create the argument parser.
    parser = argparse.ArgumentParser(
        description="Get the current pose of a specified model in Gazebo."
    )

    # Define command-line arguments.
    parser.add_argument(
        "--model-name",
        "-m",
        required=True,
        type=str,
        help="Unique instance name of the model whose pose you want to retrieve (e.g., chair_left).",
    )

    # Parse the arguments.
    args = parser.parse_args()

    try:
        # Run the function.
        current_pose = get_model_pose(target=args.model_name)

        # Display the results in a readable format.
        print(f"--- Current pose of {args.model_name} ---")
        print(
            f"Position:    x={current_pose.position.x:.4f}, y={current_pose.position.y:.4f}, z={current_pose.position.z:.4f}"
        )
        print(
            f"Orientation: x={current_pose.orientation.x:.4f}, y={current_pose.orientation.y:.4f}, z={current_pose.orientation.z:.4f}, w={current_pose.orientation.w:.4f}"
        )

    except subprocess.CalledProcessError as e:
        print(f"Error executing Gazebo command: {e.stderr}")
    except RuntimeError as e:
        print(e)
