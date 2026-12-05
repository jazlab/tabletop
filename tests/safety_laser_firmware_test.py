"""Exercise the firmware's actual qualification code, without board I/O."""

import subprocess
from pathlib import Path


def test_laser_qualification_native(tmp_path):
    project = (
        Path(__file__).resolve().parents[1] / "src/microros/tabletop_teensy"
    )
    executable = tmp_path / "laser_snapshot_test"
    subprocess.run(
        [
            "c++",
            "-std=c++14",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I",
            str(project / "include"),
            str(project / "test/laser_snapshot.cpp"),
            "-o",
            str(executable),
        ],
        check=True,
    )
    subprocess.run([executable], check=True)
