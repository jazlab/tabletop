"""EyeLink EDF file format handling and conversion.

This module provides utilities for working with EyeLink EDF (EyeLink Data
Format) files, the native format produced by EyeLink eye trackers.

EDF files are binary and require conversion to ASCII (ASC) format before
they can be processed. This module wraps the EyeLink edf2asc utility and
provides DataFrame conversion.

Functions:
    edf_to_asc: Convert EDF binary file to ASCII format.
    asc_to_df: Parse ASCII eye tracking data into a DataFrame.
    edf_to_csv: Full pipeline from EDF to CSV file.
    main: CLI entry point for EDF to CSV conversion.

Supported Data Formats:
    - Monocular: 5 columns (time, left_x, left_y, left_pupil, input)
    - Binocular: 8 columns (adds right_x, right_y, right_pupil)

Dependencies:
    Requires the edf2asc utility from EyeLink Developers Kit to be
    installed and available on PATH.

Example:
    # Convert EDF to CSV
    python -m tabletop_py.gaze.edf recording.edf -o recording.csv

    # Programmatic usage
    csv_path = edf_to_csv("recording.edf", keep_asc=False)
    df = pd.read_csv(csv_path)
"""

import argparse
import io
import logging
import os
import re
import subprocess
from typing import Iterable, Optional

import numpy as np
import pandas as pd

logger = logging.getLogger(__name__)


def edf_to_asc(
    path: str,
    cli_args: Iterable[str],
    output_dir: Optional[str] = None,
    *,
    summary: dict | None = None,
) -> str:
    """Convert the EDF file to ASC format.

    Args:
        path: The path to the EDF file.
        args: The arguments to pass to the edf2asc command.
        output_dir: The directory to save the output ASC file. If not provided,
            the output will be saved in the same directory as the EDF file with
            the same basename and .asc extension.

    Returns:
        str: The path to the output ASC file.
    """
    if not os.path.exists(path):
        raise FileNotFoundError(f"File {path} does not exist")
    if os.path.isdir(path):
        raise IsADirectoryError(f"File {path} is a directory")

    cmd = ["edf2asc", *cli_args]
    if output_dir is not None:
        if "-p" in cli_args:
            raise ValueError("Cannot use -p and output_dir together")
        os.makedirs(output_dir, exist_ok=True)
        cmd.extend(["-p", output_dir])
    else:
        output_dir = os.path.dirname(path)
    cmd.append(path)

    result = subprocess.run(cmd, check=False, capture_output=True, text=True)

    # The Linux vendor binary can return 255 for BOTH success and corrupt input.
    # Require its explicit success message and audit the SDK's sample count.
    success = re.search(
        r"^Converted successfully\s*:(.*)$", result.stdout, re.I | re.M
    )
    if not success:
        raise RuntimeError(
            f"Failed to convert EDF to ASC: {result.stdout[-500:]} {result.stderr[-500:]}"
        )
    reported = re.search(r"(\d+)\s+samples?\b", success[1], re.I)
    if summary is not None and reported:
        summary["samples"] = int(reported[1])

    basename = os.path.splitext(os.path.basename(path))[0]
    return os.path.join(output_dir, f"{basename}.asc")


def asc_to_df(
    path: str,
    input_mapping: Optional[dict[int, int]] = None,
    *,
    sync_mask: int = 0x20,
    active_low: bool = True,
) -> pd.DataFrame:
    """
    Read an EyeLink ASC file and return a DataFrame.

    Args:
        path (str): The path to the EyeLink ASC file.
        input_mapping (dict): A dictionary mapping input values to new values.
            The CLI default mapping is {127: 1, 95: 0}, matching the current
            rig's active-low EyeLink status-pin-12 sync input.

    Returns:
        DataFrame: The DataFrame containing the processed data.
    """

    with open(path, "r") as f:
        file_text = f.read().splitlines()

    df = pd.read_csv(
        io.StringIO("\n".join(file_text)),
        sep=r"\s+",
        # edf2asc -s emits numeric sample rows, not a column-name header.
        # Pandas' inferred header otherwise consumes the first real sample.
        header=None,
        index_col=False,
        na_values=["."],
        on_bad_lines="error",
    )

    if df.shape[1] == 5:
        column_names = ["time", "left_x", "left_y", "left_pupil", "input"]
    elif df.shape[1] == 8:
        column_names = [
            "time",
            "left_x",
            "left_y",
            "left_pupil",
            "right_x",
            "right_y",
            "right_pupil",
            "input",
        ]
    else:
        raise ValueError("Unknown file format")

    df.columns = column_names

    # Check if time is monotonically increasing
    if not np.all(np.diff(df["time"]) >= 0):
        non_monotonic_indices = np.where(np.diff(df["time"]) < 0)[0]
        raise RuntimeError(
            f"Time is not monotonically increasing at "
            f"{len(non_monotonic_indices)} indices: "
            f"{str(non_monotonic_indices[:5].tolist())[1:-1]}, ..."
        )

    # Start time at 0 and convert to seconds
    df["tracker_time_ms"] = df["time"]
    df["time"] = (df["time"] - df["time"][0]) / 1000.0

    # Preserve the acquisition byte even when legacy users remap 'input'.
    # Missing bytes are unknown, never an asserted TTL.
    if not 0 < sync_mask <= 255 or sync_mask & (sync_mask - 1):
        raise ValueError("sync_mask must select exactly one input bit")
    raw = df["input"].astype(
        "UInt16"
    )  # Other EyeLink setups can expose a full input word.
    df["input_raw"] = raw
    df["sync_active"] = (raw & sync_mask).eq(0 if active_low else sync_mask)
    if input_mapping is not None:
        df["input"] = df["input"].replace(input_mapping)

    return df


def edf_to_csv(
    edf_path: str,
    *,
    edf2asc_args: Iterable[str] = ("-s", "-input", "-nflags", "-y"),
    input_mapping: Optional[dict[int, int]] = None,
    output_path: Optional[str] = None,
    keep_asc: bool = False,
    sync_mask: int = 0x20,
    active_low: bool = True,
) -> str:
    """
    Convert an EDF file to a CSV file.

    Args:
        input_file (str): The path to the input ASC file.
        output_file (str): The path to the output CSV file.
    """
    if output_path is None:
        output_path = os.path.splitext(edf_path)[0] + ".csv"

    output_dir = os.path.dirname(os.path.abspath(output_path))

    logger.info(f"Converting {edf_path} to asc")
    summary = {}
    asc_path = edf_to_asc(
        edf_path, edf2asc_args, output_dir=output_dir, summary=summary
    )

    logger.info(f"Converting {asc_path} to DataFrame")
    df = asc_to_df(
        asc_path, input_mapping, sync_mask=sync_mask, active_low=active_low
    )
    if "samples" in summary and summary["samples"] != len(df):
        raise ValueError(
            f"Decoded EDF reports {summary['samples']} samples but parsed {len(df)} rows"
        )

    logger.info(f"Saving DataFrame to {output_path}")
    df.to_csv(output_path, index=False)

    if not keep_asc:
        logger.info(f"Removing {asc_path}")
        os.remove(asc_path)

    logger.info(f"Successfully converted {edf_path} to {output_path}")

    return output_path


def main(args=None):
    """Entry point for EDF to CSV conversion.

    CLI for converting EyeLink EDF binary files to ASCII/CSV format
    for processing. Requires edf2asc utility from EyeLink SDK.
    """
    logging.basicConfig(
        level=logging.INFO, format="%(levelname)s - %(message)s"
    )

    parser = argparse.ArgumentParser(
        description="Convert an EDF file to a CSV file."
    )
    parser.add_argument(
        "edf_path", type=str, help="The path to the input EDF file."
    )
    parser.add_argument(
        "--edf2asc-args",
        type=str,
        default="-s -input -nflags -y",
        help="The arguments to pass to the edf2asc command.",
    )
    parser.add_argument(
        "--input-mapping",
        type=str,
        nargs="+",
        default=["127:1", "95:0"],
        help="The input mapping to pass to the asc_to_df command. Format: 'key:value'.",
    )
    parser.add_argument(
        "-o",
        "--output-path",
        type=str,
        default=None,
        help="The path to the output CSV file. If not provided, the output will be saved in the same directory as the EDF file.",
    )
    parser.add_argument(
        "--keep-asc",
        action="store_true",
        help="Keep the ASC file after conversion. If not provided, the ASC file will be deleted.",
    )
    parser.add_argument("--sync-mask", type=lambda v: int(v, 0), default=0x20)
    parser.add_argument(
        "--active-high",
        dest="active_low",
        action="store_false",
        help="Pulse active on electrical high (rig default: active-low).",
    )
    args = parser.parse_args(args)

    args.edf2asc_args = args.edf2asc_args.split()

    args.input_mapping = {
        int(key.split(":")[0]): int(key.split(":")[1])
        for key in args.input_mapping
    }

    edf_to_csv(**vars(args))


if __name__ == "__main__":
    main()
