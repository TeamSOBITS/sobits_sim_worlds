#!/usr/bin/env python3
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.sim_control.gz_cli import get_model_pose, remove_model, spawn_model  # noqa: E402


def replace_model(
    target: str, model_type: str, model_name: str, world: str | None = None
) -> None:
    """TODO: Currently, this function does not check if the new model ID exists in Gazebo. It will just delete the old model if the model ID is invalid."""
    # 1. Get the current pose (position and orientation) of the existing model.
    pose = get_model_pose(target)

    # 2. Remove the old model from the world.
    remove_model(target, world)

    # 3. Spawn a new model with the specified model ID and name at the same pose.
    spawn_model(model_type, model_name, pose, world)

    print(
        f"Successfully replaced '{target}' with '{model_name}' ({model_type})"
    )


if __name__ == "__main__":
    import argparse
    import subprocess

    # Create the argument parser.
    parser = argparse.ArgumentParser(
        description="Replace an existing Gazebo model with another model, preserving its pose."
    )

    # Define command-line arguments.
    parser.add_argument(
        "--target",
        "-t",
        required=True,
        type=str,
        help="Name of the model currently in the world to remove and replace (e.g., chair_left).",
    )
    parser.add_argument(
        "--new-id",
        "-i",
        required=True,
        type=str,
        help="SDF model ID of the model to spawn (e.g., chair_right).",
    )
    parser.add_argument(
        "--new-name",
        "-n",
        required=True,
        type=str,
        help="Unique instance name for the model to spawn (e.g., chair_left_v2).",
    )

    # Parse the arguments.
    parser.add_argument(
        "--world",
        "-w",
        default=None,
        help="Gazebo world name (default: the running world)",
    )

    args = parser.parse_args()

    # Run the function.
    try:
        replace_model(
            target=args.target,
            model_type=args.new_id,
            model_name=args.new_name,
            world=args.world,
        )
    except subprocess.CalledProcessError as e:
        sys.exit(f"Error during model replacement (Gazebo Service Failed): {e.stderr}")
    except RuntimeError as e:
        sys.exit(f"Error during model replacement: {e}")
