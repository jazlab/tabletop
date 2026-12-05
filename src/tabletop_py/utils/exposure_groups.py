"""Infer camera-relative trigger groups from bundled, exposure-end TTL evidence.

No wall clock, ROS stamp, nearest-neighbor time join, or interpolation is used.
Inputs are per-frame video sidecars, read twice so full-resolution sessions do
not require holding every frame in memory.
"""

import argparse
import csv
import json
from bisect import bisect_left, bisect_right
from collections import Counter
from dataclasses import dataclass, field
from itertools import islice
from pathlib import Path

ARCHIVE_TYPE = "flir_camera_msgs/msg/ArchiveFrame"


@dataclass
class Run:
    """Continuous, individually valid native samples in one camera epoch."""

    row: int
    first: int
    last: int
    edges: list = field(
        default_factory=list
    )  # (first ID with new state, polarity, native stamp)


def _rows(output, topic):
    directory = output / (topic.strip("/").replace("/", "_") + "_video")
    for index, path in enumerate(
        sorted(directory.glob("segment_*_timestamps.csv"))
    ):
        expected = f"segment_{index:06d}_timestamps.csv"
        if path.name != expected:
            raise ValueError(f"Noncontiguous sidecar segments in {directory}")
        with path.open(newline="") as stream:
            for row_number, row in enumerate(csv.DictReader(stream)):
                if int(row["segment_frame_index"]) != row_number:
                    raise ValueError(f"Invalid segment row index in {path}")
                yield path.name, row_number, row


def _analyze(rows, period_ns):
    runs, counts = [], Counter()
    current = previous_id = previous_time = previous_line = None
    for index, (_, _, row) in enumerate(rows):
        counts["frames"] += 1
        fid, stamp, line = (
            int(row[k])
            for k in ("camera_frame_id", "camera_time", "line_status")
        )
        flags = {}
        for key in (
            "camera_frame_id_valid",
            "camera_time_valid",
            "line_status_valid",
            "synchronized_timestamp_valid",
        ):
            if row[key] not in ("0", "1"):
                raise ValueError(
                    f"Malformed ArchiveFrame validity flag: {key}"
                )
            flags[key] = row[key] == "1"
            if not flags[key]:
                counts["invalid_" + key.removesuffix("_valid")] += 1
        good = all(
            flags[k]
            for k in (
                "camera_frame_id_valid",
                "camera_time_valid",
                "line_status_valid",
            )
        )
        contiguous = current is not None
        if previous_id is not None and flags["camera_frame_id_valid"]:
            step = fid - previous_id
            if step != 1:
                contiguous = False
                if step > 1:
                    counts["forward_gap_events"] += 1
                    counts["missing_ids_in_forward_gaps"] += step - 1
                elif step == 0:
                    counts["adjacent_duplicate_ids"] += 1
                else:
                    counts["id_reversals_or_resets"] += 1
        if previous_time is not None and flags["camera_time_valid"]:
            dt = stamp - previous_time
            if dt <= 0:
                counts["time_repeats_or_resets"] += 1
            if abs(dt - period_ns) > 0.10 * period_ns:
                counts["native_cadence_breaks"] += 1
                contiguous = False
        previous_id = fid if flags["camera_frame_id_valid"] else None
        previous_time = stamp if flags["camera_time_valid"] else None
        if not good:
            current = None
            continue
        state = (line >> 3) & 1
        if not contiguous:
            current = Run(index, fid, fid)
            runs.append(current)
        elif previous_line != state:
            current.edges.append((fid, state, stamp))
            counts["ttl_transitions"] += 1
        current.last = fid
        previous_line = state
    return runs, counts


def _jitter(edges):
    # Fixed-width pulse trains alternate short/long intervals even with no
    # jitter. Require varying *like-polarity* intervals beyond quantization.
    for state in (0, 1):
        ids = [i for i, s, _ in edges if s == state]
        intervals = [b - a for a, b in zip(ids, ids[1:])]
        if intervals and max(intervals) - min(intervals) > 4:
            return True
    return False


def _candidates(ref, cam, period_ns):
    if min(len(ref.edges), len(cam.edges)) < 6 or not (
        _jitter(ref.edges) and _jitter(cam.edges)
    ):
        return
    offsets = set()
    # At the start of any overlap, the next transition is amongst the
    # first two edges of at least one run (allow one boundary observation).
    for left, right in (
        (ref.edges[:2], cam.edges),
        (ref.edges, cam.edges[:2]),
    ):
        for i, a, _ in left:
            for j, b, _ in right:
                if a == b:
                    offsets.update((i - j - 1, i - j, i - j + 1))
    x, y = ref.edges, cam.edges
    for offset in offsets:
        lo, hi = (
            max(ref.first, cam.first + offset),
            min(ref.last, cam.last + offset),
        )
        if hi <= lo:
            continue
        ix, iy = bisect_left(x, (lo + 1,)), bisect_left(y, (lo + 1 - offset,))
        # A transition right on the overlap boundary may exist only in one
        # camera. Never invent a transition across the boundary.
        if ix < len(x) and iy < len(y) and x[ix][1] != y[iy][1]:
            if x[ix][0] <= lo + 2:
                ix += 1
            elif y[iy][0] + offset <= lo + 2:
                iy += 1
        first = ix
        exact = 0
        residuals = set()
        clocks_agree = True
        while (
            ix < len(x)
            and iy < len(y)
            and max(x[ix][0], y[iy][0] + offset) <= hi
        ):
            error = x[ix][0] - y[iy][0] - offset
            if x[ix][1] != y[iy][1] or abs(error) > 1:
                break
            exact += error == 0
            residuals.add(error)
            # Both hardware clocks can have arbitrary origins. Compare only
            # elapsed time to corresponding edge samples. Consecutive edges
            # can shift in opposite directions, hence two frame periods of
            # end-sampling slack plus a conservative 1000 ppm drift budget.
            if ix == first:
                ref_zero, cam_zero = x[ix][2], y[iy][2]
            ref_dt, cam_dt = x[ix][2] - ref_zero, y[iy][2] - cam_zero
            if abs(ref_dt - cam_dt) > 2.2 * period_ns + 0.001 * max(
                ref_dt, cam_dt
            ):
                clocks_agree = False
            ix += 1
            iy += 1
        n = ix - first
        if (ix < len(x) and x[ix][0] < hi - 1) or (
            iy < len(y) and y[iy][0] + offset < hi - 1
        ):
            continue
        if n < 6 or not _jitter(x[first:ix]):
            continue
        # Trim to the common interior of observed edge support (no tail
        # extrapolation); TTL is sampled at exposure END, not exposure start.
        yield dict(
            offset=offset,
            start=max(x[first][0], y[iy - n][0] + offset),
            end=min(x[ix - 1][0], y[iy - 1][0] + offset),
            edges=n,
            exact=exact,
            edge_residual_frames=sorted(residuals),
            native_elapsed_consistent=clocks_agree,
        )


def export_groups(output: Path, manifest: dict, fps=120.0):
    if not 0 < fps < float("inf"):
        raise ValueError("Frame rate must be finite and positive")
    topics = {
        r["topic"]: r
        for r in manifest["topics"]
        if r.get("type") == ARCHIVE_TYPE
    }
    if not manifest["complete"] or manifest["total_failed"] != 0:
        raise ValueError("Cannot align an incomplete export")
    legacy = [
        r["topic"]
        for r in manifest["topics"]
        if r.get("type")
        in (
            "sensor_msgs/msg/Image",
            "sensor_msgs/msg/CompressedImage",
            "flir_camera_msgs/msg/ImageMetaData",
        )
    ]
    if not topics:
        if not legacy:
            return None
        result = {
            "version": 1,
            "status": "legacy_no_atomic_frame_evidence",
            "ungrouped_legacy_topics": legacy,
            "reason": "Separate image/metadata topics do not establish an atomic pixel-to-native-ID link.",
        }
        with (output / "exposure_group_report.json").open("x") as dest:
            json.dump(result, dest, indent=2)
        return result
    streams, report = {}, {}
    for topic, item in sorted(topics.items()):
        runs, stats = _analyze(_rows(output, topic), 1e9 / fps)
        if (
            item["succeeded"] != stats["frames"]
            or item["succeeded"] != item["expected"]
        ):
            raise ValueError(
                f"Archive sidecar rows differ from verified manifest for {topic}"
            )
        streams[topic] = runs
        report[topic] = {
            "counts": dict(stats),
            "continuous_runs": len(runs),
            "fits": [],
        }
    # Most evidence first, deterministic tie-break. Reference ID is scoped
    # to its run; ID values can repeat after hardware/counter resets.
    reference = max(
        streams, key=lambda t: sum(len(r.edges) for r in streams[t])
    )
    intervals = {t: {} for t in streams}
    for topic, runs in streams.items():
        if topic == reference:
            continue
        proposed = []
        for cam in runs:
            matches = list(
                islice(
                    (
                        (ref, m)
                        for ref in streams[reference]
                        for m in _candidates(ref, cam, 1e9 / fps)
                    ),
                    2,
                )
            )
            # Exact agreement is *not* enough: if all transitions differ by
            # k, offsets k-1 and k+1 are physically feasible too, even when
            # they have no exact matches. Count them BEFORE fit-quality cuts.
            if len(matches) != 1:
                report[topic]["fits"].append(
                    {
                        "row": cam.row,
                        "status": "ambiguous" if matches else "unsupported",
                    }
                )
                continue
            ref, fit = matches[0]
            if not fit["native_elapsed_consistent"]:
                report[topic]["fits"].append(
                    {
                        "row": cam.row,
                        "status": "inconsistent_native_elapsed_time",
                    }
                )
                continue
            if not {-1, 1}.issubset(fit["edge_residual_frames"]):
                report[topic]["fits"].append(
                    {"row": cam.row, "status": "ambiguous"}
                )
                continue
            if 3 * fit["exact"] <= 2 * fit["edges"]:
                report[topic]["fits"].append(
                    {"row": cam.row, "status": "insufficient_agreement"}
                )
                continue
            proposed.append((ref, cam, fit))
        # Two camera epochs must never claim the same reference observation.
        for ref, cam, fit in proposed:
            overlap = any(
                r is ref
                and c is not cam
                and max(f["start"], fit["start"]) <= min(f["end"], fit["end"])
                for r, c, f in proposed
            )
            if overlap:
                report[topic]["fits"].append(
                    {"row": cam.row, "status": "ambiguous"}
                )
                continue
            report[topic]["fits"].append(
                {
                    "row": cam.row,
                    "reference_run_row": ref.row,
                    "status": "supported",
                    **fit,
                }
            )
            intervals[topic][cam.row] = [
                (ref.row, fit["start"], fit["end"], fit["offset"])
            ]
            intervals[reference].setdefault(ref.row, []).append(
                (ref.row, fit["start"], fit["end"], 0)
            )
    with (output / "exposure_groups.csv").open("x", newline="") as dest:
        writer = csv.writer(dest)
        writer.writerow(
            [
                "topic",
                "segment_sidecar",
                "segment_frame_index",
                "camera_frame_id",
                "camera_time",
                "reference_run_row",
                "reference_frame_id",
            ]
        )
        for topic, runs in streams.items():
            starts = [run.row for run in runs]
            grouped = 0
            for i, (path, segment_row, row) in enumerate(_rows(output, topic)):
                fid, label = int(row["camera_frame_id"]), ("", "")
                pos = bisect_right(starts, i) - 1
                if pos >= 0:
                    run = runs[pos]
                    if i - run.row <= run.last - run.first:
                        for epoch, lo, hi, offset in intervals[topic].get(
                            run.row, []
                        ):
                            if lo <= fid + offset <= hi:
                                label = epoch, fid + offset
                                grouped += 1
                                break
                writer.writerow(
                    [topic, path, segment_row, fid, row["camera_time"], *label]
                )
            report[topic]["grouped_frames"] = grouped
    result = {
        "version": 1,
        "reference_topic": reference,
        "nominal_fps": fps,
        "ungrouped_legacy_topics": legacy,
        "status": "supported_groups"
        if report[reference]["grouped_frames"]
        else "no_supported_groups",
        "method": "Relative trigger inference, not an absolute clock calibration. Only contiguous native IDs "
        "and native cadence within 10% of nominal; >=6 same-polarity paired TTL transitions "
        "from jittered pulses, all within one exposure and >2/3 on the same exposure. "
        "Competing feasible offsets are rejected before checking exact agreement; both signed adjacent residuals "
        "and consistent native elapsed times are required. Ungrouped rows have blank reference keys.",
        "pixel_checks": "Verified by the native video producer (not re-decoded by the grouper): JPEG SOI/EOI "
        "and successful three-channel 8-bit decode before encoding every bundled frame.",
        "cameras": report,
    }
    with (output / "exposure_group_report.json").open("x") as dest:
        json.dump(result, dest, indent=2, allow_nan=False)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", type=Path)
    parser.add_argument("--fps", type=float, default=120.0)
    args = parser.parse_args()
    manifest = json.loads((args.export / "export_manifest.json").read_text())
    result = export_groups(args.export, manifest, args.fps)
    print("legacy/no bundled topics" if result is None else result["status"])


if __name__ == "__main__":
    main()
