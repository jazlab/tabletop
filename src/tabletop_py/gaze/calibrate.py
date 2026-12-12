"""Deprecated legacy calibration. Use gaze.pursuit_alignment and gaze.pupil_corrected.

This module provides the main entry point for calibrating gaze estimation
models. It orchestrates the full pipeline from raw ROS bag data to a
trained model:

1. Convert ROS bags to CSV (if not already done)
2. Preprocess eye tracking and marker data
3. Train and evaluate the gaze estimation model

The calibration uses data from a calibration session where the subject
tracks a known marker position, providing ground truth for training.

Functions:
    main: CLI entry point for the calibration pipeline.

Example:
    # Run calibration on a session
    python -m tabletop_py.gaze.calibrate -d /path/to/session --visualize

    # Force reprocessing of all steps
    python -m tabletop_py.gaze.calibrate -d /path/to/session --force
"""

import argparse
import logging
import os
from typing import Any, cast

import yaml

from tabletop_py.gaze.preprocess import preprocess_data
from tabletop_py.gaze.target_marker import TCP_CSV
from tabletop_py.gaze.train import train_and_evaluate

logger = logging.getLogger(__name__)


def main(args=None):
    """Entry point for full gaze calibration pipeline.

    CLI for orchestrating ROS bag conversion, preprocessing, and model
    training. Run this after collecting calibration session data.
    """
    logging.basicConfig(
        level=logging.INFO, format="%(levelname)s - %(message)s"
    )

    logger.warning(
        "Deprecated legacy pipeline; use tt-gaze-align-pursuit and tt-gaze-fit-pupil for new studies."
    )
    parser = argparse.ArgumentParser(
        description="Calibrate the gaze estimation model"
    )
    parser.add_argument(
        "-d",
        "--session-dir",
        type=str,
        default=os.path.join(os.environ["ROS_BAG_DIR"], "latest"),
        help="Path to bag directory",
    )
    parser.add_argument(
        "-c",
        "--config",
        type=str,
        default=os.path.join(
            os.environ["TABLETOP_DIR"], "config", "gaze_estimation.yaml"
        ),
        help="Path to the training config file",
    )
    parser.add_argument(
        "-s",
        "--start-time",
        type=float,
        default=0.0,
        help="The start time of the data to visualize in seconds, relative to the start of the session.",
    )
    parser.add_argument(
        "-e",
        "--end-time",
        type=float,
        default=float("inf"),
        help="The end time of the data to visualize in seconds, relative to the start of the session.",
    )
    parser.add_argument(
        "-m",
        "--marker-idx",
        type=int,
        default=None,
        help="Use a verified array slot instead of automatic right-tool target selection.",
    )
    parser.add_argument(
        "-f",
        "--force",
        action="store_true",
        help="Recompute calibration using the existing exported CSVs (never reconvert a bag)",
    )
    parser.add_argument(
        "--visualize",
        action="store_true",
        help="Visualize the calibration data",
    )

    args = parser.parse_args(args)

    if not os.path.exists(args.session_dir):
        raise FileNotFoundError(
            f"Session directory not found at {args.session_dir}"
        )

    with open(args.config, "r") as f:
        config = cast(dict[str, Any], yaml.safe_load(f))

    # Convert ROS bags to CSV files
    eyelink_path = os.path.join(args.session_dir, "eyelink_sample.csv")
    eyelink_array_path = os.path.join(
        args.session_dir, "eyelink_sample_array.csv"
    )
    markers_path = os.path.join(args.session_dir, "markers.csv")

    already_converted = (
        os.path.exists(eyelink_path) or os.path.exists(eyelink_array_path)
    ) and os.path.exists(markers_path)
    if args.marker_idx is None:
        already_converted &= os.path.exists(
            os.path.join(args.session_dir, TCP_CSV)
        )

    if not already_converted:
        raise ValueError(
            "Required gaze/marker CSVs are missing. Export the bag with tt-export "
            "or tabletop_unbag, then pass the exported CSV directory to calibration."
        )

    # Never train from a cached file whose marker selection or time limits may
    # have come from a different invocation. Keep the exported source CSVs.
    preprocess_data(
        args.session_dir,
        config,
        marker_idx=args.marker_idx,
        start_time=args.start_time,
        end_time=args.end_time,
    )

    # Train and evaluate
    train_and_evaluate(args.session_dir, config, visualize=args.visualize)


if __name__ == "__main__":
    main()
