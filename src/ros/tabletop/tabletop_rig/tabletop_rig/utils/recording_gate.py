"""Read-only startup gate. Does not create ROS nodes or contact either arm."""

import asyncio
import os
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import yaml


def _identity(st: os.stat_result) -> tuple[int, int, int, int]:
    return (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns)


@dataclass(frozen=True)
class RecorderReady:
    path: Path
    identity: tuple[int, int, int, int]

    def require_unchanged(self) -> None:
        # The recorder publishes the completed report by atomic rename.
        try:
            current = self.path.stat()
        except FileNotFoundError as exc:
            raise RuntimeError(
                "Recording session/report disappeared during startup"
            ) from exc
        if _identity(current) != self.identity:
            raise RuntimeError(
                "Recording session/report changed during startup"
            )


def _inspect(path: Path, launch_epoch: float):
    try:
        with path.open(encoding="utf-8") as stream:
            stat = os.fstat(stream.fileno())
            if stat.st_mtime < launch_epoch:
                return None
            report = yaml.safe_load(stream)
    except FileNotFoundError:
        return None
    if report.get("status") != "PASS":
        raise RuntimeError(
            "FLIR preflight failed: " + "; ".join(report.get("failures", []))
        )
    if report.get("robot_recording_preflight", {}).get("status") != "PASS":
        return None
    return RecorderReady(path, _identity(stat)), report.get(
        "metadata_rates_hz", {}
    )


async def wait_for_recording_gate(log: Callable[[str], None]) -> RecorderReady:
    bag_root = os.environ.get("ROS_BAG_DIR")
    if not bag_root:
        raise RuntimeError("ROS_BAG_DIR is required for recording preflight")
    path = Path(bag_root) / "latest" / "flir_preflight.yaml"
    epoch = float(os.environ.get("TABLETOP_TASK_LAUNCH_EPOCH", "0"))
    timeout = float(os.environ.get("TABLETOP_FLIR_PREFLIGHT_TIMEOUT", "90"))
    deadline = time.monotonic() + timeout
    log(f"Waiting for FLIR recording preflight: {path}")
    while time.monotonic() < deadline:
        checked = await asyncio.to_thread(_inspect, path, epoch)
        if checked:
            receipt, rates = checked
            log(
                "FLIR recording preflight passed: "
                + ", ".join(
                    f"{k}={v:.1f} Hz" for k, v in sorted(rates.items())
                )
            )
            return receipt
        await asyncio.sleep(0.1)
    raise RuntimeError(
        f"FLIR recording preflight did not pass within {timeout:.1f}s"
    )
