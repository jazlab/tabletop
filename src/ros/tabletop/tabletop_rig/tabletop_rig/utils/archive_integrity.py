"""Post-close FLIR checks. No DDS, no subscriptions, no hardware access."""

from __future__ import annotations

import argparse
import bisect
import json
from dataclasses import dataclass, field
from pathlib import Path

import yaml


@dataclass
class FrameEvidence:
    rows: int = 0
    invalid_jpeg: int = 0
    invalid_metadata: int = 0
    duplicate_ids: int = 0
    intervals: list[tuple[int, int]] = field(default_factory=list)
    sampled_boundaries: set[str] = field(default_factory=set)

    def add(self, frame) -> None:
        import cv2
        import numpy as np

        self.rows += 1
        payload = np.frombuffer(frame.data, dtype=np.uint8)
        framed = (
            len(payload) >= 4
            and tuple(payload[:2]) == (255, 216)
            and tuple(payload[-2:]) == (255, 217)
        )
        try:
            # UNCHANGED is deliberate: forced color turns a one-channel JPEG
            # into three identical channels and would conceal lost color.
            image = (
                cv2.imdecode(payload, cv2.IMREAD_UNCHANGED) if framed else None
            )
        except cv2.error:
            image = None
        if (
            frame.format != "bgr8; jpeg compressed bgr8"
            or image is None
            or image.ndim != 3
            or image.shape[2] != 3
            or not image.size
        ):
            self.invalid_jpeg += 1
        if not (
            frame.camera_frame_id_valid
            and frame.camera_time_valid
            and frame.line_status_valid
        ):
            self.invalid_metadata += 1
        if not frame.camera_frame_id_valid:
            return
        value = int(frame.camera_frame_id)
        # Sparse ranges keep memory proportional to discontinuities, not the
        # length of a multi-hour session. Late arrivals can fill a gap.
        spans = self.intervals
        i = bisect.bisect_right(spans, (value, float("inf")))
        if i and spans[i - 1][1] >= value:
            self.duplicate_ids += 1
            return
        left = i > 0 and spans[i - 1][1] == value - 1
        right = i < len(spans) and spans[i][0] == value + 1
        start = spans[i - 1][0] if left else value
        end = spans[i][1] if right else value
        spans[i - int(left) : i + int(right)] = [(start, end)]

    def summary(self, recorded, full, identified_drops=0):
        gaps = sum(
            b[0] - a[1] - 1 for a, b in zip(self.intervals, self.intervals[1:])
        )
        span = (
            self.intervals[-1][1] - self.intervals[0][0] + 1
            if self.intervals
            else 0
        )
        return dict(
            mode="full" if full else "boundary_sample",
            sampled_boundaries=None
            if full
            else sorted(self.sampled_boundaries),
            rows_checked=self.rows,
            bag_count=recorded,
            invalid_jpeg=self.invalid_jpeg,
            invalid_metadata=self.invalid_metadata,
            duplicate_or_reused_ids=self.duplicate_ids,
            source_reported_drops=identified_drops,
            missing_inside_native_id_span=gaps if full else None,
            observed_span_excess_over_bag_count=max(0, span - recorded),
            # No camera evidence bounds frames before first or after last ID.
            complete_scan=full and self.rows == recorded,
        )


def installed_archive_hash():
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory("flir_camera_msgs"))
    schema = json.loads((share / "msg/ArchiveFrame.json").read_text())
    return next(
        t["hash_string"]
        for t in schema["type_hashes"]
        if t["type_name"] == "flir_camera_msgs/msg/ArchiveFrame"
    )


def inspect_archive(session, full=False):
    import rosbag2_py as bag
    from flir_camera_msgs.msg import ArchiveFrame
    from rclpy.serialization import deserialize_message

    root = Path(session).resolve() / "bag"
    info = yaml.safe_load((root / "metadata.yaml").read_text())[
        "rosbag2_bagfile_information"
    ]
    counts = {
        entry["topic_metadata"]["name"]: int(entry["message_count"])
        for entry in info["topics_with_message_count"]
    }
    topics = {
        name: FrameEvidence()
        for name in counts
        if name.endswith("/archive_frame")
    }
    if not topics:
        return {}
    paths = [
        (root / name).resolve(strict=True)
        for name in info["relative_file_paths"]
    ]
    if (
        not paths
        or any(not p.is_relative_to(root) for p in paths)
        or len({(p.stat().st_dev, p.stat().st_ino) for p in paths})
        != len(paths)
    ):
        raise ValueError("invalid/duplicate MCAP split list")
    scans = (
        [(p, False) for p in paths]
        if full
        else [(paths[0], False), (paths[-1], True)]
    )
    expected_hash = installed_archive_hash()
    for path, reverse in scans:
        reader = bag.SequentialReader()
        reader.open(
            bag.StorageOptions(uri=str(path), storage_id="mcap"),
            bag.ConverterOptions("", ""),
        )
        try:
            for channel in reader.get_all_topics_and_types():
                if channel.name in topics and (
                    channel.type != "flir_camera_msgs/msg/ArchiveFrame"
                    or channel.type_description_hash != expected_hash
                ):
                    raise ValueError(
                        f"{path.name}: missing or incompatible archived schema "
                        f"for {channel.name}; use the matching capture build"
                    )
            reader.set_filter(bag.StorageFilter(topics=list(topics)))
            if reverse:
                order = bag.ReadOrder()
                order.sort_by, order.reverse = (
                    bag.ReadOrderSortBy.ReceivedTimestamp,
                    True,
                )
                if not reader.set_read_order(order):
                    raise RuntimeError(
                        "MCAP has no reverse index; full offline verification needed"
                    )
                # Switching order alone leaves Jazzy's reader at its previous
                # cursor (the beginning of this split); explicitly seek past
                # the last record before reading backwards.
                reader.seek((1 << 63) - 1)
            seen = {}
            inspected = 0
            while reader.has_next() and (full or inspected < 96):
                topic, data, _ = reader.read_next()
                inspected += 1
                if not full and seen.get(topic, 0) >= 3:
                    continue
                frame = deserialize_message(data, ArchiveFrame)
                if not full:
                    topics[topic].sampled_boundaries.add(
                        "end" if reverse else "start"
                    )
                if (
                    not full
                    and reverse
                    and any(
                        a <= frame.camera_frame_id <= b
                        for a, b in topics[topic].intervals
                    )
                ):
                    # First/last samples can overlap in a very short bag. Full
                    # verification (not this sample) is authoritative for duplicates.
                    continue
                topics[topic].add(frame)
                seen[topic] = seen.get(topic, 0) + 1
                if not full and all(seen.get(n, 0) >= 3 for n in topics):
                    break
        finally:
            reader.close()
    return {
        n.split("/")[-2]: s.summary(
            counts[n],
            full,
            counts.get(n.replace("/archive_frame", "/archive_drop"), 0),
        )
        for n, s in topics.items()
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session")
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    print(json.dumps(inspect_archive(args.session, args.full)))
