"""Shared, session-pinned metadata for task provenance and recorder closeout."""

import json
import os
import subprocess
import tempfile
import time
from pathlib import Path

TASK_CONFIG = "task_config.json"
TASK_CLOSEOUT = "task_closeout.json"


def write_session_json(path: Path, data: dict) -> None:
    staging = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=path.parent,
            prefix=f".{path.name}.",
            delete=False,
        ) as stream:
            staging = Path(stream.name)
            # Same NAS session directory, and no half-written handshake.
            json.dump(data, stream, indent=2, allow_nan=False)
        staging.replace(path)
    finally:
        if staging is not None:
            staging.unlink(missing_ok=True)


def code_revision():
    try:
        result = subprocess.check_output(
            ["git", "rev-parse", "HEAD"],
            cwd=os.environ.get("TABLETOP_DIR", "/tabletop"),
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=2,
        )
        return result.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def wait_for_task_closeout(
    session: Path, *, timeout: float = 5.0
) -> dict | None:
    """No delay for a recorder-only run. Never wait indefinitely for a task."""
    path = session / TASK_CLOSEOUT
    end = time.monotonic() + timeout
    while path.is_file():
        try:
            result = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {"status": "unverified"}
        if result.get("session_id") != session.name:
            return {"status": "wrong_session"}
        if result.get("status") != "running":
            return result
        remaining = end - time.monotonic()
        if remaining <= 0:
            return {"status": "ack_timeout"}
        time.sleep(min(0.05, remaining))
    return None
