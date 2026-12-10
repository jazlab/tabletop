"""DDS -> real rosbag2 writer -> on-disk audit, with six synthetic publishers.

No camera SDK, robot messages, or robot services. Run on a private ROS domain.
"""

import os
import subprocess
import sys
from pathlib import Path


def test_six_camera_archives_on_disk(tmp_path):
    result = subprocess.run(
        [sys.executable, str(Path(__file__).resolve()), str(tmp_path)],
        capture_output=True,
        text=True,
        timeout=45,
        env={**os.environ, "ROS_DOMAIN_ID": "183", "ROS_LOCALHOST_ONLY": "1"},
    )
    assert result.returncode == 0, result.stdout + result.stderr


def scenario(root):
    import time

    import cv2
    import numpy as np
    import rclpy
    import rosbag2_py as bag
    import yaml
    from flir_camera_msgs.msg import ArchiveFrame
    from rclpy.qos import qos_profile_sensor_data
    from tabletop_rig.utils.session_integrity import (
        CAMERAS,
        build_session_report,
    )

    root = Path(root)
    (root / "flir_preflight.yaml").write_text("status: PASS\n")
    rclpy.init()
    node = rclpy.create_node("offline_archive_qc_fixture")
    pubs = [
        node.create_publisher(
            ArchiveFrame,
            f"/cam_sync/{name}/archive_frame",
            qos_profile_sensor_data,
        )
        for name in CAMERAS
    ]
    options = bag.RecordOptions()
    options.topics = [p.topic_name for p in pubs]
    options.rmw_serialization_format = "cdr"
    options.disable_keyboard_controls = True
    recorder = bag.Recorder(
        bag.StorageOptions(uri=str(root / "bag"), storage_id="mcap"),
        options,
        "warn",
        "test_archive_recorder",
    )
    recorder.start_spin()
    recorder.record()
    try:
        until = time.monotonic() + 8
        while not all(p.get_subscription_count() for p in pubs):
            if time.monotonic() > until:
                raise RuntimeError("DDS did not match all six archive topics")
            time.sleep(0.02)
        ok, jpg = cv2.imencode(
            ".jpg", np.full((24, 24, 3), [0, 0, 200], np.uint8)
        )
        assert ok
        for j in range(120):
            for i, p in enumerate(pubs):
                p.publish(
                    ArchiveFrame(
                        camera_frame_id_valid=True,
                        camera_time_valid=True,
                        line_status_valid=True,
                        camera_frame_id=i * 1000 + j,
                        camera_time=round(j * 1e9 / 120),
                        line_status=8 if j in range(61, 73) else 0,
                        format="bgr8; jpeg compressed bgr8",
                        data=bytes(jpg),
                    )
                )
            time.sleep(1 / 120)
        time.sleep(0.25)
    finally:
        recorder.stop()
        recorder.stop_spin()
        node.destroy_node()
        rclpy.shutdown()
    for full in (False, True):
        report = build_session_report(root, full_archive=full)
        rows = [r for r in report["checks"] if r["name"] in CAMERAS]
        assert len(rows) == 6
        for r in rows:
            assert r["level"] == ("PASS" if full else "WARN"), r
            data = yaml.safe_load(r["detail"])
            assert data["bag_count"] == 120
            assert data["rows_checked"] == (120 if full else 6), data


if __name__ == "__main__":
    scenario(sys.argv[1])
