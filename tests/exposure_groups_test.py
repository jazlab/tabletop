import csv
import json

import pytest

from tabletop_py.utils.exposure_groups import ARCHIVE_TYPE, export_groups

EDGES = (7, 10, 27, 30, 68, 72, 94, 98, 132, 136)


def camera(root, name, start, edges, change=None, *, frames=150, dropped=()):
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
        count = 0
        for i in range(frames):
            if i in dropped:
                continue
            row = [
                count,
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
            count += 1
    return dict(
        topic="/" + name, type=ARCHIVE_TYPE, expected=count, succeeded=count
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
def test_exact_edge_match_wins_over_neighboring_offsets(tmp_path, delay):
    a = camera(tmp_path, "a", 100, EDGES)
    b = camera(tmp_path, "b", 0, [e + delay for e in EDGES])
    report = export_groups(tmp_path, manifest(a, b))
    assert report["status"] == "supported_groups"
    (fit,) = (
        f
        for f in report["cameras"]["/b"]["fits"]
        if f["status"] == "supported"
    )
    assert fit["status"] == "supported"
    assert fit["offset"] == 100 - delay
    assert fit["exact"] == fit["edges"] == len(EDGES)
    assert fit["feasible_candidates"] == 3
    assert fit["eligible_candidates"] == 1
    assert fit["edge_residual_frames"] == [0]
    with (tmp_path / "exposure_groups.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert rows[20]["reference_frame_id"] == "120"
    assert rows[170 + delay]["reference_frame_id"] == "120"


@pytest.mark.parametrize("second_shifts", [{}, {1: 1, 6: -1}])
def test_select_stronger_reference_epoch_but_reject_equal_support(
    tmp_path, second_shifts
):
    def restart(i, row):
        if i >= 150:
            row[1] -= 150
            row[2] -= 150 * 8333333
        return row

    edges = (
        *EDGES,
        *(150 + e + second_shifts.get(k, 0) for k, e in enumerate(EDGES)),
    )
    a = camera(tmp_path, "a", 100, edges, restart, frames=300)
    b = camera(tmp_path, "b", 0, EDGES)
    report = export_groups(tmp_path, manifest(a, b), extend_edges=False)
    (fit,) = report["cameras"]["/b"]["fits"]
    assert fit["eligible_candidates"] == 2
    if second_shifts:
        assert fit["status"] == "supported"
        assert fit["reference_run_row"] == 0
        assert fit["exact"] == 10
        assert fit["runner_up_exact"] == 8
    else:
        assert fit["status"] == "ambiguous"
        assert fit["runner_up_exact"] == 10
        assert report["status"] == "no_supported_groups"


STRETCH_EDGES = (*EDGES, 158, 162, 184, 190, 215, 224, 261, 263, 283, 293)


def _camera_groups(tmp_path, name):
    with (tmp_path / "exposure_groups.csv").open() as f:
        return {
            int(row["camera_frame_id"]): row["reference_frame_id"]
            for row in csv.DictReader(f)
            if row["topic"] == "/" + name
        }


def test_dropped_frame_preserves_native_offset_on_supported_sides(tmp_path):
    a = camera(tmp_path, "z", 100, STRETCH_EDGES, frames=310)
    b = camera(tmp_path, "b", 12, STRETCH_EDGES, frames=310, dropped=(150,))
    report = export_groups(tmp_path, manifest(a, b), extend_edges=False)
    assert report["reference_topic"] == "/z"
    assert (
        report["cameras"]["/b"]["counts"]["missing_ids_in_forward_gaps"] == 1
    )
    fits = report["cameras"]["/b"]["fits"]
    assert [fit["status"] for fit in fits] == [
        "supported",
        "supported",
        "bridged",
        "bridged",
    ]
    assert all(fit["offset"] == 88 for fit in fits)
    groups = _camera_groups(tmp_path, "b")
    assert groups[32] == "120"
    assert groups[161] == "249"
    assert 162 not in groups
    assert groups[163] == "251"
    assert groups[182] == "270"
    assert groups[12] == groups[321] == ""


@pytest.mark.parametrize("frame_advance", [0, 1])
def test_does_not_bridge_a_clock_disagreement_or_changed_offset(
    tmp_path, frame_advance
):
    def change_after_gap(i, row):
        if i > 150:
            row[1] += frame_advance
            row[2] += 8333333
        return row

    a = camera(tmp_path, "z", 100, STRETCH_EDGES, frames=310)
    b = camera(
        tmp_path,
        "b",
        12,
        STRETCH_EDGES,
        change_after_gap,
        frames=310,
        dropped=(150,),
    )
    camera_report = export_groups(tmp_path, manifest(a, b))["cameras"]["/b"]
    assert [fit["status"] for fit in camera_report["fits"]] == [
        "supported",
        "supported",
    ]
    assert camera_report["fits"][1]["offset"] == 88 - frame_advance
    assert (
        camera_report["counts"].get("cadence_consistent_gaps", 0)
        == frame_advance
    )
    assert camera_report["bridged_frames"] == 0
    groups = _camera_groups(tmp_path, "b")
    assert groups[32] == "120"
    assert groups[161] == groups[163 + frame_advance] == ""
    assert groups[182 + frame_advance] == "270"


def test_does_not_bridge_contradictory_observed_ttl(tmp_path):
    def flip_ttl_in_short_run(i, row):
        if 145 <= i <= 147:
            row[3] ^= 8
        return row

    a = camera(tmp_path, "z", 100, STRETCH_EDGES + (298, 302), frames=315)
    b = camera(
        tmp_path,
        "b",
        12,
        STRETCH_EDGES,
        flip_ttl_in_short_run,
        frames=298,
        dropped=(141, 150),
    )
    camera_report = export_groups(tmp_path, manifest(a, b))["cameras"]["/b"]
    assert (
        sum(fit["status"] == "supported" for fit in camera_report["fits"]) == 2
    )
    assert camera_report["counts"]["cadence_consistent_gaps"] == 2
    assert camera_report["bridged_frames"] == 0
    assert _camera_groups(tmp_path, "b")[157] == ""


def _camera_rows(tmp_path, topic):
    with (tmp_path / "exposure_groups.csv").open() as f:
        return {
            int(r["camera_frame_id"]): (
                r["reference_frame_id"],
                r["alignment_method"],
            )
            for r in csv.DictReader(f)
            if r["topic"] == topic
        }


def test_clock_checked_edges_are_bounded_labeled_and_allow_proven_drop(
    tmp_path,
):
    def small_drift(i, row):
        row[2] += i * 2500
        return row

    edges = [700 + e for e in EDGES]
    a = camera(tmp_path, "a", 100, edges, frames=1500)
    b = camera(
        tmp_path, "b", 12, edges, small_drift, frames=1500, dropped=(690, 840)
    )
    data = export_groups(tmp_path, manifest(a, b))["cameras"]["/b"]
    assert data["edge_extended_frames"] == 1198
    rows = _camera_rows(tmp_path, "/b")
    assert rows[118] == ("", "")
    assert rows[119] == ("207", "edge_clock")
    assert rows[718] == ("806", "edge_clock")
    assert rows[719] == ("807", "ttl")
    assert rows[848] == ("936", "ttl")
    assert rows[1448] == ("1536", "edge_clock")
    assert rows[1449] == ("", "")
    assert {702, 852}.isdisjoint(rows)


def test_extension_does_not_cross_clock_reset_or_inconsistent_counter(
    tmp_path,
):
    def clock_reset(i, row):
        if i >= 145:
            row[2] += 20_000_000
        return row

    a = camera(tmp_path, "a", 100, EDGES, frames=200)
    b = camera(tmp_path, "b", 12, EDGES, clock_reset, frames=200)
    export_groups(tmp_path, manifest(a, b))
    rows = _camera_rows(tmp_path, "/b")
    assert rows[156] == ("244", "edge_clock")
    assert rows[157] == rows[211] == ("", "")


@pytest.mark.parametrize("clock_conflict", [False, True])
def test_extension_stops_at_first_conflict(tmp_path, clock_conflict):
    def damage(i, row):
        if clock_conflict:
            # Drift away and back without tripping the adjacent-period check.
            row[2] += {143: 500_000, 144: 1_000_000, 145: 500_000}.get(i, 0)
        elif i in (144, 145):
            row[3] ^= 8
        return row

    # Extra edges after the other stream ends keep A the reference when
    # testing a false TTL transition on B.
    a = camera(tmp_path, "a", 100, (*EDGES, 172, 174, 180, 183), frames=190)
    b = camera(tmp_path, "b", 12, EDGES, damage, frames=170, dropped=(142,))
    export_groups(tmp_path, manifest(a, b))
    rows = _camera_rows(tmp_path, "/b")
    assert rows[153] == ("241", "edge_clock")
    assert rows[155] == ("243", "edge_clock")
    assert rows[156] == rows[160] == ("", "")


def test_extension_does_not_use_phase_ambiguous_anchor(tmp_path):
    a = camera(tmp_path, "a", 100, EDGES)
    b = camera(tmp_path, "b", 12, [e + (k == 1) for k, e in enumerate(EDGES)])
    data = export_groups(tmp_path, manifest(a, b))["cameras"]["/b"]
    assert data["grouped_frames"] > 0
    assert data["edge_extended_frames"] == 0
    assert _camera_rows(tmp_path, "/b")[12] == ("", "")


def test_reference_gap_keeps_hole_when_other_camera_recorded_it(tmp_path):
    a = camera(
        tmp_path,
        "a",
        100,
        STRETCH_EDGES + (304, 308),
        frames=315,
        dropped=(150,),
    )
    b = camera(tmp_path, "b", 12, STRETCH_EDGES, frames=300)
    report = export_groups(tmp_path, manifest(a, b))
    assert report["reference_topic"] == "/a"
    assert report["cameras"]["/b"]["bridged_frames"] > 0
    groups = _camera_groups(tmp_path, "b")
    assert groups[161] == "249"
    assert groups[162] == ""
    assert groups[163] == "251"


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
