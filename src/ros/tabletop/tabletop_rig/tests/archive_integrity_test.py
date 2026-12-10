"""Offline disk test: write an indexed MCAP; no ROS graph or camera."""

import cv2
import numpy as np
import rosbag2_py as bag
from flir_camera_msgs.msg import ArchiveFrame
from rclpy.serialization import serialize_message
from tabletop_rig.utils.archive_integrity import (
    inspect_archive,
    installed_archive_hash,
)


def test_gaps_duplicates_empty_jpeg_and_absent_fields_in_stored_records(
    tmp_path,
):
    root = tmp_path / "bag"
    topic = "/cam_sync/test/archive_frame"
    writer = bag.SequentialWriter()
    writer.open(
        bag.StorageOptions(uri=str(root), storage_id="mcap"),
        bag.ConverterOptions("", ""),
    )
    writer.create_topic(
        bag.TopicMetadata(
            id=0,
            name=topic,
            type="flir_camera_msgs/msg/ArchiveFrame",
            serialization_format="cdr",
            type_description_hash=installed_archive_hash(),
        )
    )
    ok, jpeg = cv2.imencode(".jpg", np.full((20, 30, 3), 128, np.uint8))
    assert ok
    ok, gray = cv2.imencode(".jpg", np.full((20, 30), 128, np.uint8))
    assert ok
    for seq, ident in enumerate([100, 101, 103, 104, 104, 106, 105, 107]):
        f = ArchiveFrame(
            camera_frame_id=ident,
            camera_time=100000 * seq,
            camera_frame_id_valid=True,
            camera_time_valid=True,
            line_status_valid=seq != 3,
            format="bgr8; jpeg compressed bgr8",
            data=b"" if seq == 2 else bytes(gray if seq == 5 else jpeg),
        )
        writer.write(topic, serialize_message(f), 1000000 + seq)
    writer.close()
    evidence = inspect_archive(tmp_path, full=True)["test"]
    assert evidence["complete_scan"] and evidence["rows_checked"] == 8
    assert evidence["invalid_jpeg"] == 2 and evidence["invalid_metadata"] == 1
    assert (
        evidence["duplicate_or_reused_ids"]
        == evidence["missing_inside_native_id_span"]
        == 1
    )
    bounded = inspect_archive(tmp_path)["test"]
    assert not bounded["complete_scan"] and bounded["rows_checked"] == 6
    assert bounded["sampled_boundaries"] == ["end", "start"]
    assert bounded["missing_inside_native_id_span"] is None
