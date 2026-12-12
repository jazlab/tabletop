# Copyright 2026 Jazlab
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Offline integration: generated MCAPs, installed C++ worker, CPU video only."""

import csv
import json
import os
import shutil
import struct
import subprocess
from pathlib import Path

import pytest
import yaml

rb = pytest.importorskip("rosbag2_py")
from ament_index_python.packages import get_package_prefix  # noqa: E402
from flir_camera_msgs.msg import ArchiveFrame  # noqa: E402
from rclpy.serialization import serialize_message  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String, UInt32  # noqa: E402


def bag(path, messages):
    writer = rb.SequentialWriter()
    writer.open(
        rb.StorageOptions(uri=str(path), storage_id="mcap"),
        rb.ConverterOptions("", ""),
    )
    for topic, name, values in messages:
        writer.create_topic(rb.TopicMetadata(0, topic, name, "cdr"))
        for i, msg in enumerate(values):
            writer.write(topic, serialize_message(msg), 1000 + i)
    del writer  # finalize indexes/metadata before native preflight
    return path


def worker(path, out, *args):
    binary = (
        Path(get_package_prefix("tabletop_unbag")) / "lib/tabletop_unbag/unbag"
    )
    return subprocess.run(
        [binary, str(path), "-o", str(out), "--minimum-free-gb", "0", *args],
        text=True,
        capture_output=True,
    )


def second_split(path, *, hardlink=False):
    meta = path / "metadata.yaml"
    m = yaml.safe_load(meta.read_text())
    info = m["rosbag2_bagfile_information"]
    src = path / info["relative_file_paths"][0]
    dst = path / "second.mcap"
    if hardlink:
        os.link(src, dst)
    else:
        shutil.copyfile(src, dst)
    info["relative_file_paths"].append(dst.name)
    info["files"].append({**info["files"][0], "path": dst.name})
    meta.write_text(yaml.safe_dump(m))
    return dst


def edit_mcap(file, damage):
    """Edit finalized test-only summary; no payload is processed by preflight."""
    data = bytearray(file.read_bytes())
    pos, hits = 8, 0
    while pos < len(data) - 8:
        code, size = struct.unpack_from("<BQ", data, pos)
        begin = pos + 9
        rec = data[begin : begin + size]
        if code == 3 and b"std_msgs/msg/UInt32" in rec:
            if damage == "field":
                assert b"uint32 data" in rec
                data[begin : begin + size] = rec.replace(
                    b"uint32 data", b"uint64 data"
                )
                hits += 1
            elif damage == "comment":
                i = rec.index(b"#") + 2
                data[begin + i] = ord("X")
                hits += 1
        if code == 4 and b"/counter" in rec and damage == "missing":
            struct.pack_into("<H", data, begin + 2, 0)
            hits += 1
        pos = begin + size
    assert hits
    file.write_bytes(data)


@pytest.mark.parametrize(
    "damage", ["field", "missing", "comment", "hardlink", "hash"]
)
def test_every_selected_split_preflight_before_any_output(tmp_path, damage):
    path = bag(
        tmp_path / "bag",
        [
            ("/counter", "std_msgs/msg/UInt32", [UInt32(data=7)]),
            ("/label", "std_msgs/msg/String", [String(data="abc")]),
        ],
    )
    split = second_split(path, hardlink=damage == "hardlink")
    if damage == "hash":
        meta = path / "metadata.yaml"
        m = yaml.safe_load(meta.read_text())
        for topic in m["rosbag2_bagfile_information"][
            "topics_with_message_count"
        ]:
            if topic["topic_metadata"]["name"] == "/counter":
                topic["topic_metadata"]["type_description_hash"] = (
                    "RIHS01_" + "ab" * 32
                )
        meta.write_text(yaml.safe_dump(m))
    elif damage != "hardlink":
        edit_mcap(split, damage)
    out = tmp_path / "never-written"
    p = worker(path, out, "--check-schemas-only")
    assert (p.returncode == 0) == (damage == "comment"), p.stderr
    assert not out.exists()
    if damage != "hardlink":
        p = worker(path, out, "--check-schemas-only", "--topics", "/label")
        assert p.returncode == 0, p.stderr
        assert not out.exists()
    if damage != "comment":
        p = worker(path, out)
        assert p.returncode and not out.exists()


@pytest.mark.parametrize("damage", [None, "truncated", "monochrome"])
def test_bundled_video_and_exact_native_fields(tmp_path, damage):
    import cv2
    import numpy as np

    ok, jpeg = cv2.imencode(".jpg", np.zeros((64, 64, 3), dtype=np.uint8))
    assert ok
    bad_payload = jpeg.tobytes()[:-2]
    if damage == "monochrome":
        ok, gray = cv2.imencode(".jpg", np.zeros((64, 64), dtype=np.uint8))
        assert ok and cv2.imdecode(gray, cv2.IMREAD_UNCHANGED).ndim == 2
        bad_payload = gray.tobytes()
    frames = []
    for i in range(3):
        f = ArchiveFrame()
        f.header.stamp.sec = 10  # deliberately identical
        f.camera_frame_id = 2**60 + i
        f.camera_time = 2**61 + i * 8333333
        f.host_arrival_time = 1700000000000000000 + i
        f.line_status = 8 * (i % 2)
        f.camera_time_valid = f.camera_frame_id_valid = f.line_status_valid = (
            True
        )
        f.synchronized_timestamp_valid = False
        f.format = "bgr8; jpeg compressed bgr8"
        f.data = bad_payload if damage and i == 1 else jpeg.tobytes()
        frames.append(f)
    source = bag(
        tmp_path / "bag",
        [
            (
                "/cam/archive_frame",
                "flir_camera_msgs/msg/ArchiveFrame",
                frames,
            ),
            ("/counter", "std_msgs/msg/UInt32", [UInt32(data=8)]),
        ],
    )
    out = tmp_path / "export"
    p = worker(
        source, out, "--handlers", "video", "csv", "--video-codec", "libx264"
    )
    if damage:
        expected = (
            "three-channel 8-bit color"
            if damage == "monochrome"
            else "SOI/EOI"
        )
        assert p.returncode and expected in p.stderr, p.stderr
        assert not list(out.rglob("*.mkv"))
        return
    assert p.returncode == 0, p.stderr
    manifest = json.loads((out / "export_manifest.json").read_text())
    assert manifest["total_succeeded"] == 4
    video = next(out.rglob("*.mkv"))
    with next(out.rglob("*_timestamps.csv")).open() as f:
        rows = list(csv.DictReader(f))
    assert [int(r["camera_frame_id"]) for r in rows] == [
        f.camera_frame_id for f in frames
    ]
    assert [int(r["camera_time"]) for r in rows] == [
        f.camera_time for f in frames
    ]
    assert [int(r["line_status"]) for r in rows] == [0, 8, 0]
    assert [r["pts_adjusted"] for r in rows] == ["0", "1", "1"]
    assert all(r["synchronized_timestamp_valid"] == "0" for r in rows)
    reader = cv2.VideoCapture(str(video))
    assert sum(reader.read()[0] for _ in range(4)) == 3
    reader.release()


def test_legacy_image_topics_still_decode_without_new_native_metadata(
    tmp_path,
):
    import cv2
    import numpy as np

    ok, jpeg = cv2.imencode(".jpg", np.zeros((64, 64, 3), dtype=np.uint8))
    assert ok
    msg = CompressedImage(
        format="bgr8; jpeg compressed bgr8", data=jpeg.tobytes()
    )
    src = bag(
        tmp_path / "legacy",
        [
            (
                "/cam/image_raw/compressed",
                "sensor_msgs/msg/CompressedImage",
                [msg],
            )
        ],
    )
    out = tmp_path / "export"
    p = worker(src, out, "--handlers", "video", "--video-codec", "libx264")
    assert p.returncode == 0, p.stderr
    with next(out.rglob("*_timestamps.csv")).open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 1 and "camera_frame_id" not in rows[0]


def test_declared_but_never_recorded_schema_cannot_block_used_topics(tmp_path):
    src = bag(
        tmp_path / "bag",
        [
            ("/counter", "std_msgs/msg/UInt32", []),
            ("/label", "std_msgs/msg/String", [String(data="used")]),
        ],
    )
    edit_mcap(next(src.glob("*.mcap")), "field")
    out = tmp_path / "export"
    p = worker(src, out)
    assert p.returncode == 0, p.stderr
    assert (
        json.loads((out / "export_manifest.json").read_text())[
            "total_succeeded"
        ]
        == 1
    )
