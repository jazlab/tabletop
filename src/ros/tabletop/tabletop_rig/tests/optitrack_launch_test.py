"""Exercise launch loading without letting system Python see the gaze venv."""

import os
import shutil
import subprocess
from pathlib import Path

import pytest


def test_optitrack_launch_does_not_need_the_gaze_package(tmp_path):
    ros2 = shutil.which("ros2")
    if ros2 is None:
        pytest.skip("requires the ROS launch CLI")
    launch_file = (
        Path(__file__).resolve().parent.parent
        / "launch"
        / "optitrack.launch.py"
    )
    paths = [
        p
        for p in os.environ.get("PYTHONPATH", "").split(os.pathsep)
        if p and "/src" not in p and ".venv" not in p
    ]
    result = subprocess.run(
        [ros2, "launch", str(launch_file), "--show-args"],
        env={
            **os.environ,
            "PYTHONPATH": os.pathsep.join(paths),
            "ROS_LOG_DIR": str(tmp_path),
        },
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "'config_file'" in result.stdout
