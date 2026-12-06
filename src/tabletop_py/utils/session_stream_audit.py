"""Read-only continuity checks on the low-bandwidth exported stream CSVs."""

import csv
from pathlib import Path

TEENSY_GAP_NS = 30_000_000


def _stamp(row):
    return int(row["header.stamp.sec"]) * 10**9 + int(
        row["header.stamp.nanosec"]
    )


def _task_intervals(output):
    path = output / "tabletop_task_event.csv"
    if not path.is_file():
        return [], {
            "status": "no_task_events",
            "start": 0,
            "end": 0,
            "outcome": 0,
        }
    intervals, start = [], None
    starts = ends = outcomes = 0
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            event = row["event_type"]
            if event == "1":
                starts += 1
                start = _stamp(row)
            elif event == "2":
                ends += 1
                end = _stamp(row)
                if start is not None and end > start:
                    intervals.append((start, end))
                    start = None
            elif event in {"14", "15", "16"}:
                outcomes += 1
    return intervals, {
        "status": "checked"
        if 0 < starts == ends == outcomes == len(intervals)
        else "unverified",
        "start": starts,
        "end": ends,
        "outcome": outcomes,
    }


def _stream(path, expected, intervals, *, optitrack):
    def new_counts():
        return dict(
            messages=0,
            largest_header_gap_ns=0,
            repeated_or_reversed_stamps=0,
            header_gaps_over_30ms=0,
            missing_received_counts=0,
            missing_native_ids=0,
            counter_discontinuities=0,
            native_counter_pairs_checked=0,
        )

    whole, task = new_counts(), new_counts()
    previous = None
    if path.is_file():
        with path.open(newline="") as stream:
            for row in csv.DictReader(stream):
                stamp = _stamp(row)
                active = any(start <= stamp < end for start, end in intervals)
                whole["messages"] += 1
                task["messages"] += active
                received = int(row["received_count"]) if optitrack else None
                native = int(row["native_frame_number"]) if optitrack else None
                if previous is not None:
                    old_stamp, old_active, old_count, old_native = previous
                    for counts in (
                        (whole, task) if active and old_active else (whole,)
                    ):
                        gap = stamp - old_stamp
                        counts["largest_header_gap_ns"] = max(
                            counts["largest_header_gap_ns"], gap
                        )
                        counts["repeated_or_reversed_stamps"] += gap <= 0
                        counts["header_gaps_over_30ms"] += gap > TEENSY_GAP_NS
                        if optitrack:
                            advance = received - old_count
                            counts["missing_received_counts"] += max(
                                0, advance - 1
                            )
                            if native >= 0 and old_native >= 0:
                                counts["native_counter_pairs_checked"] += 1
                                step = native - old_native
                                # The two loss counters may overlap. Do not add them.
                                counts["missing_native_ids"] += max(
                                    0, step - 1
                                )
                                counts["counter_discontinuities"] += (
                                    step <= 0 or advance <= 0
                                )
                previous = stamp, active, received, native
    return dict(
        status="checked"
        if whole["messages"] == expected and expected
        else "unverified",
        manifest_messages=expected,
        whole_recording=whole,
        in_task=task if intervals else None,
    )


def audit_export_streams(output: Path, selected: dict) -> dict:
    intervals, boundaries = _task_intervals(output)
    result = {
        "task_intervals_ns": intervals,
        "task_boundaries": boundaries,
        "note": "Receipt/native counter gaps may overlap. Header gaps are not exact loss counts.",
        "streams": {},
    }
    for topic, filename, optitrack in (
        ("/teensy/sensor", "teensy_sensor.csv", False),
        ("/optitrack/frame_identity", "optitrack_frame_identity.csv", True),
    ):
        if topic in selected:
            result["streams"][topic] = _stream(
                output / filename,
                selected[topic],
                intervals,
                optitrack=optitrack,
            )
    return result
