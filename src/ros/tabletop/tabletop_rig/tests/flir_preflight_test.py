from array import array
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml
from flir_camera_msgs.msg import ArchiveFrame
from tabletop_rig.utils.flir_preflight import (
    CAMERAS,
    evaluate_preflight,
    usable_archive_sample,
)


def test_preflight_passes_with_images_calibration_and_full_rates():
    images = set(CAMERAS)
    calibration = {camera: {} for camera in CAMERAS}
    rates = {camera: 119.8 for camera in CAMERAS}

    status, failures = evaluate_preflight(images, calibration, rates, 115.0)

    assert status == "PASS"
    assert failures == []


def test_preflight_reports_each_missing_requirement():
    missing = CAMERAS[0]
    images = set(CAMERAS) - {missing}
    calibration = {camera: {} for camera in CAMERAS if camera != missing}
    rates = {camera: 120.0 for camera in CAMERAS}
    rates[missing] = 90.0

    status, failures = evaluate_preflight(images, calibration, rates, 115.0)

    assert status == "FAIL"
    assert any(
        "no decodable color archive frame" in reason for reason in failures
    )
    assert any("no CameraInfo" in reason for reason in failures)
    assert any("90.0 Hz" in reason for reason in failures)


def test_archive_preflight_checks_actual_color_bytes_and_independent_validity():
    valid = ArchiveFrame(
        format="bgr8; jpeg compressed bgr8",
        camera_frame_id_valid=True,
        camera_time_valid=True,
        line_status_valid=True,
    )
    for shape, expected in [((24, 32, 3), True), ((24, 32), False)]:
        ok, encoded = cv2.imencode(".jpg", np.zeros(shape, dtype=np.uint8))
        assert ok
        valid.data = array("B", encoded.tobytes())
        assert usable_archive_sample(valid) is expected
    valid.data = array("B", [255, 216, 255, 217])
    assert not usable_archive_sample(valid)


@pytest.mark.parametrize(
    "missing",
    ["camera_frame_id_valid", "camera_time_valid", "line_status_valid"],
)
def test_archive_preflight_rejects_absent_native_value(missing):
    ok, jpeg = cv2.imencode(".jpg", np.zeros((16, 16, 3), dtype=np.uint8))
    assert ok
    frame = ArchiveFrame(
        format="bgr8; jpeg compressed bgr8",
        data=array("B", jpeg.tobytes()),
        camera_frame_id_valid=True,
        camera_time_valid=True,
        line_status_valid=True,
    )
    setattr(frame, missing, False)
    assert not usable_archive_sample(frame)


def test_recorder_selects_one_archive_image_stream_and_drop_evidence_per_camera():
    config = Path(__file__).resolve().parents[1] / "config"
    topics = yaml.safe_load((config / "rosbag.yaml").read_text())["topics"]
    qos = yaml.safe_load((config / "rosbag_qos.yaml").read_text())
    expected = {
        f"/cam_sync/{name}/{stream}"
        for name in CAMERAS
        for stream in ("archive_frame", "archive_drop")
    }
    selected = [topic for topic in topics if topic.startswith("/cam_sync/")]
    assert set(selected) == expected and len(selected) == len(expected)
    assert all(
        qos[t]["reliability"]
        == ("best_effort" if t.endswith("/archive_frame") else "reliable")
        for t in selected
    )
    driver = yaml.safe_load((config / "flir_synchronized.yaml").read_text())
    assert set(driver["cameras"]) == set(CAMERAS)
    assert driver["camera_params_common"]["archive_frames"] is True
