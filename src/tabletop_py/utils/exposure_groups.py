"""Infer camera-relative trigger groups from bundled, exposure-end TTL evidence.

No wall clock, ROS stamp, nearest-neighbor time join, or interpolation is used.
Inputs are per-frame video sidecars, scanned in bounded memory. Only the short
windows used for native-clock edge checks are held frame by frame.
"""

import argparse
import csv
import json
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path

ARCHIVE_TYPE = "flir_camera_msgs/msg/ArchiveFrame"
EDGE_EXTENSION_SECONDS = 5.0
EDGE_CLOCK_TOLERANCE_PERIODS = 0.10


@dataclass
class Run:
    """Continuous, individually valid native samples in one camera epoch."""

    row: int
    first: int
    last: int
    epoch: int
    first_state: int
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


def _expected_gap(step, elapsed, period_ns):
    # Require a positive ID jump with the expected native clock advance. Allow
    # cadence jitter and clock drift, but never hide a one-frame discrepancy.
    expected = step * period_ns
    tolerance = min(0.25 * period_ns, 0.10 * period_ns + 0.001 * expected)
    return step > 1 and abs(elapsed - expected) <= tolerance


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
        bridgeable = (
            good
            and current is not None
            and not contiguous
            and _expected_gap(
                fid - previous_id, stamp - previous_time, period_ns
            )
        )
        previous_id = fid if flags["camera_frame_id_valid"] else None
        previous_time = stamp if flags["camera_time_valid"] else None
        if not good:
            current = None
            continue
        state = (line >> 3) & 1
        if not contiguous:
            epoch = current.epoch if bridgeable else index
            if bridgeable:
                counts["cadence_consistent_gaps"] += 1
            current = Run(index, fid, fid, epoch, state)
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


def _elapsed_agrees(ref_dt, cam_dt, period_ns):
    return abs(ref_dt - cam_dt) <= 2.2 * period_ns + 0.001 * max(
        ref_dt, cam_dt
    )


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
            if not _elapsed_agrees(ref_dt, cam_dt, period_ns):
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
            first_edge_clock_ns=[x[first][2], y[iy - n][2]],
            last_edge_clock_ns=[x[ix - 1][2], y[iy - 1][2]],
        )


def _select_fit(references, cam, period_ns):
    """Choose the strongest exact edge support, never break a tie by order."""
    best_by_mapping = {}
    feasible = consistent = eligible = 0
    for ref in references:
        for fit in _candidates(ref, cam, period_ns):
            feasible += 1
            if not fit["native_elapsed_consistent"]:
                continue
            consistent += 1
            exact = fit["exact"]
            if 3 * exact <= 2 * fit["edges"]:
                continue
            eligible += 1
            # Fits with the same offset on either side of a verified
            # reference gap are evidence for the same mapping, not a tie.
            key = ref.epoch, fit["offset"]
            if (
                key not in best_by_mapping
                or exact > best_by_mapping[key][1]["exact"]
            ):
                best_by_mapping[key] = ref, fit

    ranked = sorted(
        best_by_mapping.values(),
        key=lambda match: match[1]["exact"],
        reverse=True,
    )
    runner_up_exact = ranked[1][1]["exact"] if len(ranked) > 1 else None

    evidence = dict(
        feasible_candidates=feasible,
        eligible_candidates=eligible,
        runner_up_exact=runner_up_exact,
    )
    if not ranked:
        if not feasible:
            return None, "unsupported", evidence
        if not consistent:
            return None, "inconsistent_native_elapsed_time", evidence
        return None, "insufficient_agreement", evidence
    best = ranked[0]
    if runner_up_exact == best[1]["exact"]:
        return None, "ambiguous", evidence
    return best, "supported", evidence


def _line_pattern(run, shift, lo, hi):
    """Line3 state and transitions on an observed contiguous interval."""
    start = bisect_left(run.edges, (lo - shift + 1,))
    stop = bisect_left(run.edges, (hi - shift + 1,))
    state = run.edges[start - 1][1] if start else run.first_state
    return state, [
        (fid + shift, level) for fid, level, _ in run.edges[start:stop]
    ]


def _observed_pairs(ref_runs, cam_runs, offset, lo, hi):
    """Intersect ordered runs, excluding frame IDs missing in either camera."""
    ref_idx, cam_idx = 0, 0
    while ref_idx < len(ref_runs) and cam_idx < len(cam_runs):
        ref, cam = ref_runs[ref_idx], cam_runs[cam_idx]
        start = max(lo, ref.first, cam.first + offset)
        end = min(hi, ref.last, cam.last + offset)
        if start <= end:
            yield ref, cam, start, end
        if ref.last <= cam.last + offset:
            ref_idx += 1
        else:
            cam_idx += 1


def _bridge_claims(left, right, ref_runs, cam_runs, period_ns):
    """Offer new groups only inside two agreeing, directly observed fits."""
    left_ref, left_cam, before = left
    right_ref, right_cam, after = right
    offset = before["offset"]
    lo, hi = before["end"] + 1, after["start"] - 1
    if (
        lo > hi
        or offset != after["offset"]
        or left_ref.epoch != right_ref.epoch
        or left_cam.epoch != right_cam.epoch
        or (left_ref is right_ref and left_cam is right_cam)
    ):
        return []
    ref_before, cam_before = before["last_edge_clock_ns"]
    ref_after, cam_after = after["first_edge_clock_ns"]
    ref_dt, cam_dt = ref_after - ref_before, cam_after - cam_before
    if min(ref_dt, cam_dt) <= 0 or not _elapsed_agrees(
        ref_dt, cam_dt, period_ns
    ):
        return []

    # Walk the overlapping observed spans; absent IDs never produce a group.
    # Line3 must agree wherever both sides have a recorded sample in the bridge.
    claims = []
    for ref, cam, start, end in _observed_pairs(
        ref_runs, cam_runs, offset, lo, hi
    ):
        if _line_pattern(ref, 0, start, end) != _line_pattern(
            cam, offset, start, end
        ):
            return []
        claims.append((ref, cam, dict(start=start, end=end, offset=offset)))
    return claims


def _overlaps_claim(claim, other):
    ref, _, fit = claim
    r, _, f = other
    return r is ref and max(f["start"], fit["start"]) <= min(
        f["end"], fit["end"]
    )


def _record_claim(intervals, topic, reference, claim, method):
    ref, cam, fit = claim
    lo, hi = fit["start"], fit["end"]
    intervals[topic].setdefault(cam.row, []).append(
        (ref.row, lo, hi, fit["offset"], method)
    )
    intervals[reference].setdefault(ref.row, []).append(
        (ref.row, lo, hi, 0, "reference")
    )


@dataclass
class EdgeWindow:
    side: str
    offset: int
    ref_zero_ns: int
    cam_zero_ns: int
    rate: float  # Camera ns per reference ns; independent clock origins.
    spans: list  # (reference run, camera run, inclusive reference ID bounds)


def _edge_windows(accepted, ref_runs, cam_runs, frame_limit, tolerance_ns):
    """Use only the two outer, exact TTL fits of an unambiguous mapping."""
    mappings = {
        (ref.epoch, cam.epoch, fit["offset"]) for ref, cam, fit in accepted
    }
    if frame_limit == 0 or len(mappings) != 1:
        return
    ((ref_epoch, cam_epoch, offset),) = mappings
    ref_runs = [r for r in ref_runs if r.epoch == ref_epoch]
    cam_runs = [r for r in cam_runs if r.epoch == cam_epoch]
    for side, claim in (
        ("head", min(accepted, key=lambda c: c[2]["start"])),
        ("tail", max(accepted, key=lambda c: c[2]["end"])),
    ):
        ref, cam, fit = claim
        if fit["edge_residual_frames"] != [0]:
            continue
        r0, c0 = fit["first_edge_clock_ns"]
        r1, c1 = fit["last_edge_clock_ns"]
        ref_dt, cam_dt = r1 - r0, c1 - c0
        if min(ref_dt, cam_dt) <= 0 or abs(ref_dt - cam_dt) > 0.001 * ref_dt:
            continue
        rate = cam_dt / ref_dt
        start, end = fit["start"], fit["end"]
        rx = bisect_left(ref.edges, (start,))
        cx = bisect_left(cam.edges, (start - offset,))
        pairs = list(
            zip(
                ref.edges[rx : rx + fit["edges"]],
                cam.edges[cx : cx + fit["edges"]],
            )
        )
        if len(pairs) != fit["edges"] or any(
            ri != ci + offset
            or rs != cs
            or abs((ct - c0) - rate * (rt - r0)) > tolerance_ns
            for (ri, rs, rt), (ci, cs, ct) in pairs
        ):
            continue
        if side == "head":
            lo, hi, rz, cz = start - frame_limit, start - 1, r0, c0
        else:
            lo, hi, rz, cz = end + 1, end + frame_limit, r1, c1
        spans = list(_observed_pairs(ref_runs, cam_runs, offset, lo, hi))
        if spans:
            yield EdgeWindow(side, offset, rz, cz, rate, spans)


def _run_row(run, fid):
    return run.row + fid - run.first


def _edge_samples(output, topic, ranges):
    """Load just the requested native clock and Line3 samples by stream row."""
    indices = iter(sorted(ranges))
    lo, hi = next(indices, (0, -1))
    samples = {}
    for i, (_, _, row) in enumerate(_rows(output, topic)):
        while i > hi:
            window = next(indices, None)
            if window is None:
                return samples
            lo, hi = window
        if lo <= i <= hi:
            # The outer validation consults only individually valid runs.
            samples[i] = (
                int(row["camera_time"]),
                (int(row["line_status"]) >> 3) & 1,
            )
    return samples


def _edge_claims(window, ref_samples, cam_samples, tolerance_ns):
    """Walk outward and keep only the prefix preceding the first conflict."""
    backward = window.side == "head"
    offset = window.offset
    spans = reversed(window.spans) if backward else window.spans
    for ref, cam, lo, hi in spans:
        ids = range(hi, lo - 1, -1) if backward else range(lo, hi + 1)
        first = last = None
        stopped = False
        worst = 0.0
        for fid in ids:
            ref_time, ref_state = ref_samples[_run_row(ref, fid)]
            cam_time, cam_state = cam_samples[_run_row(cam, fid - offset)]
            elapsed = window.rate * (ref_time - window.ref_zero_ns)
            err = abs((cam_time - window.cam_zero_ns) - elapsed)
            if ref_state != cam_state or err > tolerance_ns:
                stopped = True
                break
            if first is None:
                first = fid
            last = fid
            worst = max(worst, err)
        if first is not None:
            yield (
                ref,
                cam,
                dict(
                    start=min(first, last),
                    end=max(first, last),
                    offset=offset,
                    side=window.side,
                    max_clock_residual_ns=worst,
                ),
            )
        if stopped:
            return


def export_groups(
    output: Path, manifest: dict, fps=120.0, *, extend_edges=True
):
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
    # Most edges first; prefer the longest continuous edge run on a tie.
    # Reference ID is scoped to its run and can repeat after a camera reset.
    reference = max(
        streams,
        key=lambda t: (
            sum(len(r.edges) for r in streams[t]),
            max((len(r.edges) for r in streams[t]), default=0),
        ),
    )
    intervals = {t: {} for t in streams}
    ref_epochs = defaultdict(list)
    for run in streams[reference]:
        ref_epochs[run.epoch].append(run)
    ref_index = {run.row: i for i, run in enumerate(streams[reference])}
    period_ns = 1e9 / fps
    tolerance_ns = EDGE_CLOCK_TOLERANCE_PERIODS * period_ns
    frame_limit = int(fps * EDGE_EXTENSION_SECONDS) if extend_edges else 0
    windows, sample_ranges = {}, defaultdict(list)
    for topic, runs in streams.items():
        if topic == reference:
            continue
        cam_index = {run.row: i for i, run in enumerate(runs)}
        proposed = []
        for cam in runs:
            match, status, evidence = _select_fit(
                streams[reference], cam, period_ns
            )
            if match is None:
                report[topic]["fits"].append(
                    {"row": cam.row, "status": status, **evidence}
                )
                continue
            ref, fit = match
            proposed.append((ref, cam, {**fit, **evidence}))
        # Two camera epochs must never claim the same reference observation.
        accepted = []
        for claim in proposed:
            ref, cam, fit = claim
            if any(
                other is not claim and _overlaps_claim(claim, other)
                for other in proposed
            ):
                report[topic]["fits"].append(
                    {"row": cam.row, "status": "ambiguous"}
                )
                continue
            accepted.append(claim)
        # A continuous camera run can have independent anchors on both sides
        # of a reference gap. These extra fits must not override direct fits.
        extra_fits = []
        for ref, cam, fit in accepted:
            offset = fit["offset"]
            for other in ref_epochs[ref.epoch]:
                if (
                    other is ref
                    or other.last < cam.first + offset
                    or other.first > cam.last + offset
                ):
                    continue
                extra, _, evidence = _select_fit((other,), cam, period_ns)
                if extra is not None and extra[1]["offset"] == offset:
                    claim = other, cam, {**extra[1], **evidence}
                    if not any(
                        _overlaps_claim(claim, old) for old in accepted
                    ):
                        extra_fits.append(claim)
        accepted.extend(
            claim
            for claim in extra_fits
            if not any(
                other is not claim and _overlaps_claim(claim, other)
                for other in extra_fits
            )
        )
        for claim in accepted:
            ref, cam, fit = claim
            report[topic]["fits"].append(
                {
                    "row": cam.row,
                    "reference_run_row": ref.row,
                    "status": "supported",
                    **fit,
                }
            )
            _record_claim(intervals, topic, reference, claim, "ttl")
        accepted.sort(key=lambda claim: (claim[1].row, claim[2]["start"]))
        claimed = list(accepted)
        for left, right in zip(accepted, accepted[1:]):
            ref_span = streams[reference][
                ref_index[left[0].row] : ref_index[right[0].row] + 1
            ]
            cam_span = runs[
                cam_index[left[1].row] : cam_index[right[1].row] + 1
            ]
            bridged = _bridge_claims(
                left, right, ref_span, cam_span, period_ns
            )
            if any(
                _overlaps_claim(claim, old)
                for claim in bridged
                for old in claimed
            ):
                continue
            for claim in bridged:
                ref, cam, fit = claim
                report[topic]["fits"].append(
                    {
                        "row": cam.row,
                        "reference_run_row": ref.row,
                        "status": "bridged",
                        **fit,
                    }
                )
                _record_claim(intervals, topic, reference, claim, "gap_bridge")
            claimed.extend(bridged)
        if frame_limit and not any(
            fit["status"] == "ambiguous" for fit in report[topic]["fits"]
        ):
            for window in _edge_windows(
                accepted, streams[reference], runs, frame_limit, tolerance_ns
            ):
                windows.setdefault(topic, []).append(window)
                for ref, cam, lo, hi in window.spans:
                    sample_ranges[reference].append(
                        (_run_row(ref, lo), _run_row(ref, hi))
                    )
                    sample_ranges[topic].append(
                        (
                            _run_row(cam, lo - window.offset),
                            _run_row(cam, hi - window.offset),
                        )
                    )
    if windows:
        ref_samples = _edge_samples(
            output, reference, sample_ranges[reference]
        )
        for topic, topic_windows in windows.items():
            cam_samples = _edge_samples(output, topic, sample_ranges[topic])
            for window in topic_windows:
                for claim in _edge_claims(
                    window, ref_samples, cam_samples, tolerance_ns
                ):
                    ref, cam, fit = claim
                    report[topic]["fits"].append(
                        {
                            "row": cam.row,
                            "reference_run_row": ref.row,
                            "status": "edge_clock",
                            **fit,
                        }
                    )
                    _record_claim(
                        intervals, topic, reference, claim, "edge_clock"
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
                "alignment_method",
            ]
        )
        for topic, runs in streams.items():
            starts = [run.row for run in runs]
            grouped = 0
            for i, (path, segment_row, row) in enumerate(_rows(output, topic)):
                fid, label = int(row["camera_frame_id"]), ("", "", "")
                pos = bisect_right(starts, i) - 1
                if pos >= 0:
                    run = runs[pos]
                    if i - run.row <= run.last - run.first:
                        for epoch, lo, hi, offset, method in intervals[
                            topic
                        ].get(run.row, []):
                            if lo <= fid + offset <= hi:
                                label = epoch, fid + offset, method
                                grouped += 1
                                break
                writer.writerow(
                    [topic, path, segment_row, fid, row["camera_time"], *label]
                )
            report[topic]["grouped_frames"] = grouped
            if topic != reference:
                for name, status in (
                    ("bridged_frames", "bridged"),
                    ("edge_extended_frames", "edge_clock"),
                ):
                    report[topic][name] = sum(
                        fit["end"] - fit["start"] + 1
                        for fit in report[topic]["fits"]
                        if fit["status"] == status
                    )
    result = {
        "version": 4,
        "reference_topic": reference,
        "nominal_fps": fps,
        "edge_extension": {
            "enabled": extend_edges,
            "max_nominal_seconds_per_edge": EDGE_EXTENSION_SECONDS,
            "native_clock_tolerance_frames": EDGE_CLOCK_TOLERANCE_PERIODS,
        },
        "ungrouped_legacy_topics": legacy,
        "status": "supported_groups"
        if report[reference]["grouped_frames"]
        else "no_supported_groups",
        "method": "Relative trigger inference, not an absolute clock calibration. Only contiguous native IDs "
        "and native cadence within 10% of nominal; >=6 same-polarity paired TTL transitions "
        "from jittered pulses, all within one exposure and >2/3 on the same exposure, with consistent native elapsed times. "
        "Select the unique eligible offset and reference epoch with the most exact edge matches. "
        "Between agreeing direct fits, bridge positive frame-ID gaps only when hardware clock advance matches the IDs "
        "and both cameras' observed Line3 states agree. Outside the outer exact TTL fits of a single unambiguous "
        "mapping, optionally extend up to five nominal seconds within the same clock and counter epochs, "
        "stopping at any contradictory Line3 sample or if the drift-adjusted native-clock residual "
        "exceeds one tenth of a frame period. Do not fill in missing frames. "
        "Equal support or overlapping claims stay ungrouped. Ungrouped rows have blank reference keys.",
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
    parser.add_argument("--no-edge-extension", action="store_true")
    args = parser.parse_args()
    manifest = json.loads((args.export / "export_manifest.json").read_text())
    result = export_groups(
        args.export,
        manifest,
        args.fps,
        extend_edges=not args.no_edge_extension,
    )
    print("legacy/no bundled topics" if result is None else result["status"])


if __name__ == "__main__":
    main()
