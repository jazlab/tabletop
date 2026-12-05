import csv
import json

import pytest

from tabletop_py.utils.exposure_groups import ARCHIVE_TYPE, export_groups

EDGES = (7, 10, 27, 30, 68, 72, 94, 98, 132, 136)


def camera(root, name, start, edges, change=None):
    folder = root / f"{name}_video"
    folder.mkdir()
    with (folder / "segment_000000_timestamps.csv").open("w") as dest:
        writer = csv.writer(dest)
        writer.writerow(
            [
                "segment_frame_index",
                "camera_frame_id",
                "camera_time",
                "line_status",
                "camera_frame_id_valid",
                "camera_time_valid",
                "line_status_valid",
                "synchronized_timestamp_valid",
                "header_stamp_ns",
            ]
        )
        for i in range(150):
            row = [
                i,
                start + i,
                10**16 + 100 * start + i * 8333333,
                8 * (sum(x <= i for x in edges) % 2),
                1,
                1,
                1,
                0,
                111,
            ]
            writer.writerow(change(i, row) if change else row)
    return dict(
        topic="/" + name, type=ARCHIVE_TYPE, expected=150, succeeded=150
    )


def manifest(*items):
    return {"complete": True, "total_failed": 0, "topics": items}


def test_jittered_offset_native_metadata_adjacent_edges_no_extrapolation(
    tmp_path,
):
    a = camera(tmp_path, "a", 200, EDGES)
    b = camera(
        tmp_path,
        "b",
        12,
        [e + {1: 1, 6: -1}.get(k, 0) for k, e in enumerate(EDGES)],
    )
    report = export_groups(tmp_path, manifest(a, b))
    assert report["status"] == "supported_groups"
    (fit,) = report["cameras"]["/b"]["fits"]
    assert (fit["offset"], fit["edges"], fit["exact"]) == (188, 10, 8)
    with (tmp_path / "exposure_groups.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 300
    assert (
        rows[20]["reference_frame_id"]
        == rows[170]["reference_frame_id"]
        == "220"
    )
    assert (
        rows[0]["reference_frame_id"] == rows[-1]["reference_frame_id"] == ""
    )
    assert (
        json.loads((tmp_path / "exposure_group_report.json").read_text())
        == report
    )


@pytest.mark.parametrize(
    "edges", [[], [12, 17], [10, 15, 30, 35, 50, 55, 70, 75]]
)
def test_no_evidence_not_a_match_even_with_identical_native_ids(
    tmp_path, edges
):
    m = manifest(
        camera(tmp_path, "a", 10, edges), camera(tmp_path, "b", 10, edges)
    )
    assert export_groups(tmp_path, m)["status"] == "no_supported_groups"


def test_half_adjacent_edges_ambiguous(tmp_path):
    a = camera(tmp_path, "a", 100, EDGES)
    b = camera(tmp_path, "b", 0, [e + (k % 2) for k, e in enumerate(EDGES)])
    assert (
        export_groups(tmp_path, manifest(a, b))["status"]
        == "no_supported_groups"
    )


def test_disagreeing_native_elapsed_times_reject_even_unique_edge_fingerprint(
    tmp_path,
):
    def drift(i, row):
        row[2] += (
            i * 450000
        )  # 5.4% too fast, locally within per-frame cadence window
        return row

    a = camera(tmp_path, "a", 100, EDGES)
    b = camera(
        tmp_path,
        "b",
        0,
        [e + {1: 1, 6: -1}.get(k, 0) for k, e in enumerate(EDGES)],
        drift,
    )
    report = export_groups(tmp_path, manifest(a, b))
    assert report["status"] == "no_supported_groups"
    assert (
        report["cameras"]["/b"]["fits"][0]["status"]
        == "inconsistent_native_elapsed_time"
    )


@pytest.mark.parametrize("delay", [0, 1])
def test_uniform_relative_edge_delays_leave_neighboring_offsets_feasible(
    tmp_path, delay
):
    a = camera(tmp_path, "a", 100, EDGES)
    b = camera(tmp_path, "b", 0, [e + delay for e in EDGES])
    report = export_groups(tmp_path, manifest(a, b))
    assert report["status"] == "no_supported_groups"
    assert report["cameras"]["/b"]["fits"][0]["status"] == "ambiguous"


def test_gaps_resets_missing_fields_do_not_bridge(tmp_path):
    def damage(i, row):
        if i >= 20:
            row[1] += 4
        if i >= 45:
            row[1] -= 18
            row[2] -= 500000000
        if i == 75:
            row[6] = 0
        if i == 100:
            row[1] -= 1
        return row

    m = manifest(
        camera(tmp_path, "a", 100, EDGES),
        camera(tmp_path, "b", 0, EDGES, damage),
    )
    report = export_groups(tmp_path, m)
    counts = report["cameras"]["/b"]["counts"]
    assert counts["missing_ids_in_forward_gaps"] == 5
    assert (
        counts["id_reversals_or_resets"]
        == counts["time_repeats_or_resets"]
        == 1
    )
    assert (
        counts["adjacent_duplicate_ids"] == counts["invalid_line_status"] == 1
    )
    assert report["status"] == "no_supported_groups"


def test_legacy_not_assigned_and_short_sidecar_fails(tmp_path):
    legacy = export_groups(
        tmp_path, manifest({"topic": "/cam", "type": "sensor_msgs/msg/Image"})
    )
    assert legacy["status"] == "legacy_no_atomic_frame_evidence"
    assert not (tmp_path / "exposure_groups.csv").exists()
    a = camera(tmp_path, "a", 0, EDGES)
    a.update(expected=151, succeeded=151)
    with pytest.raises(ValueError, match="sidecar rows"):
        export_groups(tmp_path, manifest(a))
