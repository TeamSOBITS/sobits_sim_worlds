#!/usr/bin/env python3
"""Command line of sobits_sim_worlds.sim_control.gz_cli.remove_model."""
import subprocess
import sys
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # the sobits_sim_worlds package of this source tree
from sobits_sim_worlds.sim_control.gz_cli import remove_model  # noqa: E402


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(
        description="Remove a model from the Gazebo simulation environment."
    )

    parser.add_argument(
        "--model-name",
        "-n",
        required=True,
        type=str,
        help="Name of the model to remove from the Gazebo simulation.",
    )

    parser.add_argument(
        "--world",
        "-w",
        default=None,
        help="Gazebo world name (default: the running world)",
    )

    args = parser.parse_args()

    try:
        remove_model(target=args.model_name, world=args.world)
    except subprocess.CalledProcessError as e:
        sys.exit(f"Error executing Gazebo service: {e.stderr}")
    except RuntimeError as e:
        sys.exit(f"Error: {e}")
