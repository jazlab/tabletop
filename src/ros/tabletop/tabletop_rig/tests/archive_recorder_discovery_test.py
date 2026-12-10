"""Use the actual recorder and YAML against synthetic FLIR publishers, no hardware."""

import os
import subprocess
import sys
from pathlib import Path


def test_configured_archive_streams_reach_mcap_without_preview_duplicates(
    tmp_path,
):
    result = subprocess.run(
        [sys.executable, str(Path(__file__).resolve()), str(tmp_path / "bag")],
        env={
            **os.environ,
            "ROS_DOMAIN_ID": "176",
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        },
        capture_output=True,
        text=True,
        timeout=25,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def _scenario(destination):
    from argparse import Namespace
    from array import array
    from time import monotonic, sleep

    import cv2
    import numpy as np
    import rclpy
    import rosbag2_py
    import yaml
    from flir_camera_msgs.msg import ArchiveDrop, ArchiveFrame
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage
    from tabletop_rig.utils.diagnostic_rosbag_recorder import _make_recorder
    from tabletop_rig.utils.flir_preflight import usable_archive_sample

    config = Path(__file__).resolve().parents[1] / "config"
    topics = [
        t
        for t in yaml.safe_load((config / "rosbag.yaml").read_text())["topics"]
        if t.startswith("/cam_sync/")
    ]
    rclpy.init()
    node = rclpy.create_node("archive_discovery_test_only")
    recorder = _make_recorder(
        Namespace(
            output=destination,
            storage="mcap",
            max_bag_size=0,
            max_cache_size=0,
            all_topics=False,
            all_services=False,
            topics=topics,
            services=[],
            use_sim_time=False,
            qos_profile_overrides_path=str(config / "rosbag_qos.yaml"),
            log_level="info",
            per_topic_loss_debug=False,
        )
    )
    recorder.start_spin()
    recorder.record()
    try:
        # Create endpoints *after* recording starts, as during delayed discovery.
        sensor = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
        producers = {
            t: node.create_publisher(ArchiveFrame, t, sensor)
            if t.endswith("/archive_frame")
            else node.create_publisher(ArchiveDrop, t, 8)
            for t in topics
        }
        preview_topic = topics[0].rsplit("/", 1)[0] + "/archive_preview"
        optional_preview = node.create_publisher(
            CompressedImage, preview_topic, sensor
        )
        deadline = monotonic() + 8
        while any(
            not pub.get_subscription_count() for pub in producers.values()
        ):
            assert monotonic() < deadline, (
                "recorder did not discover all configured publishers"
            )
            rclpy.spin_once(node, timeout_sec=0.05)
        assert not optional_preview.get_subscription_count()
        ok, jpeg = cv2.imencode(
            ".jpg", np.full((24, 32, 3), (10, 20, 220), np.uint8)
        )
        assert ok
        frame = ArchiveFrame(
            format="bgr8; jpeg compressed bgr8",
            camera_frame_id_valid=True,
            camera_time_valid=True,
            line_status_valid=True,
            camera_frame_id=73,
            camera_time=1234,
            line_status=0,
            data=array("B", jpeg.tobytes()),
        )
        for t, pub in producers.items():
            pub.publish(
                frame
                if t.endswith("/archive_frame")
                else ArchiveDrop(
                    camera_frame_id=74,
                    camera_frame_id_valid=True,
                    reason="publisher_queue_full",
                )
            )
        optional_preview.publish(CompressedImage(data=frame.data))
        sleep(0.3)
    finally:
        recorder.stop()
        recorder.stop_spin()
        node.destroy_node()
        rclpy.shutdown()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=destination, storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    recorded = []
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic.endswith("/archive_frame"):
            sample = deserialize_message(raw, ArchiveFrame)
            assert sample.camera_frame_id == 73 and usable_archive_sample(
                sample
            )
        else:
            drop = deserialize_message(raw, ArchiveDrop)
            assert (
                drop.camera_frame_id == 74
                and drop.reason == "publisher_queue_full"
            )
        recorded.append(topic)
    assert sorted(recorded) == sorted(topics)


if __name__ == "__main__":
    _scenario(sys.argv[1])
