# Offline session export

`tt-export` exports a finalized MCAP session to per-topic CSVs and timestamped
H.264 videos, using the existing C++ `tabletop_unbag` exporter. It does not
launch a task or command either robot. Original bags are mounted read-only.

## Recommended daily workflow

Keep recordings and final exports on the NAS; use local SSD only for temporary
CSV spools. This needs space for the spools, not for another full raw recording.
Run exports between sessions: offline conversion competes with acquisition for
CPU, GPU, network, and storage bandwidth.

From the host, after the task and recorder have finished:

```bash
cd /path/to/tabletop
source setup.bash
tt-export /mnt/tabletop-nas/sessions/SESSION_NAME \
  --skip-unmatched-images --pause-rig --check
tt-export /mnt/tabletop-nas/sessions/SESSION_NAME \
  --skip-unmatched-images --pause-rig
```

Replace the workspace and session paths. `--check` validates readiness without
creating directories or stopping services. `--pause-rig` explicitly permits
temporarily stopping the running UR, FLIR, Teensy, OptiTrack, and EyeLink
services. Their original container IDs are saved in the output directory and
only those previously running are restarted when the command exits, including
after an ordinary error or Ctrl-C. It refuses a detected active TableTop task,
recorder, or export. Do not start a new task while exporting. A host crash or
forced kill can require manually restoring the saved services.

Prerequisites are the normal host Python environment, Docker, a built
`tabletop_unbag`, and the local `jazlabtabletop/ros-base` image. The default GPU
path also needs a working NVIDIA driver/container runtime with video support.
Use `--video-codec libx264` for CPU encoding; it can be substantially slower.
No container image is implicitly downloaded.

Default destinations and limits:

| Item | Default |
| --- | --- |
| Final export | `SESSION_NAME/export/` on first run, a new `export-UUID/` on each retry |
| Temporary CSV spools | a new `WORKSPACE/.cache/export-scratch/SESSION_NAME-PATH_HASH-UUID/` |
| Initial scratch/output free-space reserve | 150 GB / 250 GB |
| Video | H.264 NVENC, constant-quality setting 28, nominal 120 Hz |
| Segments | 300 seconds, exact per-frame timestamp sidecars |
| Worker jobs | 6 |

Use `--output`, `--scratch-root`, and the `--minimum-*-gb` options for other
destinations or session sizes. These reserves are checks, not quotas or size
predictions. The worker also checks remaining output space while exporting.
For a configured NAS backend, both input and output must resolve to the
expected mounted CIFS share; a missing mount cannot silently fall back to local
disk. `--nas-source //server/share` sets an explicit expected share.

Completed CSV spools are deleted by the exporter. Failed or interrupted work
can leave temporary files; keep them for inspecting the failure.
The command never deletes the original MCAP/EDF. Original recordings remain
the archival source; an export is not an independent backup.

## Unmatched images and video timing

New bags use a single `/cam_sync/<camera>/archive_frame` channel per camera.
Each message contains its JPEG, native frame ID, hardware clock, exposure-end
Line3 state and validity flags. A frame with an invalid live timestamp is still
exported. The video sidecar carries these native fields, even for duplicate
header stamps. `synchronized_timestamp_valid` means the live arrival-time
estimator assigned a slot; a late callback around an estimator reset can be
assigned the wrong slot even when this flag is true. The exporter preserves
`header_stamp_ns`, not a corrected exposure time. Video playback timestamps
and segment boundaries also derive from this header; the sidecar's
`video_pts_us` is the pre-mux value and the current MKV stores millisecond
ticks. Neither field is a frame identity or a reliable cross-stream join key.
Decode in order within a segment and use `segment_frame_index` for frame
lookup, exposure groups for camera-to-camera matching, and matched TTL edges
to align the native clocks of different devices.

For **legacy bags**, the launcher requires `--skip-unmatched-images` when nonempty
`image_raw_unmatched` topics exist. This is an explicit omission of those image
messages only: their metadata is still exported and their original frames remain
in the MCAP. They are **not** automatically matched, inserted into videos, or
filled with fabricated frames. If unmatched images are scientifically important,
export them separately with the lower-level exporter and retain their raw clock
and frame-ID information.

The standard six camera streams can use six concurrent NVENC sessions. A tested
driver opened only eight encoder contexts; exporting six normal plus six rare
unmatched streams together exceeded that limit. The launcher therefore refuses
more than six nonempty video topics in GPU mode. Changing `--jobs` alone does
not limit the number of persistent per-topic encoders.

Videos are lossy viewing/pose-tracking proxies, not bit-exact camera archives.
The nominal video frame rate does not replace actual exposure timing. For
bundled recordings, use the native frame evidence and exposure groups below.
Header/bag timestamps remain available in segment sidecars, including repeats;
equal ROS timestamps do not prove simultaneous exposure. Conversion preserves
recorded timing; it cannot repair missing acquisition data. See the
[exporter README](https://github.com/jazlab/tabletop/blob/rig-reliability/src/ros/tabletop/tabletop_unbag/README.md)
for low-level options and resume semantics.

## Offline exposure groups

For bundled streams the launcher automatically writes `exposure_groups.csv`
and `exposure_group_report.json`. Every exported frame has a row indexed by
topic, segment and segment-frame index; only supported matches have a
`(reference_run_row, reference_frame_id)` group key. Different cameras need
not start with equal frame IDs. Relative group IDs are not absolute exposure
times and the result is not a calibration of inter-camera exposure skew.
Legacy pixel/metadata streams do not have an atomic identity link and receive
no inferred group assignment. The original videos are never trimmed.

The fitter checks continuity of camera IDs and adjacent native timestamps
(within 10% of the nominal 120 Hz period); invalid metadata, gaps and clock
resets break runs for direct matching. It compares both polarities of multiple jittered pulses;
a transition sampled at exposure end may appear on adjacent captures.
At least six edges in the overlap must agree to within one frame, more than
two thirds exactly, with nonperiodic like-polarity intervals. From fits that
pass these checks, the exporter selects the offset and reference run with the
**most exact edge matches**. A perfect match can therefore beat neighboring
offsets that are one frame off throughout. Equal support or two runs claiming
the same reference frames leave the affected pairs ungrouped. Between two
direct fits with the same offset, the fitter can carry that offset across a
dropout when the positive frame ID jump agrees with native elapsed time and
the Line3 state agrees wherever both cameras recorded the same frame. Clock
resets and invalid metadata cannot be bridged. These matches are reported as
`bridged` in the report. The paired native elapsed times for direct fits must agree within
2.2 nominal periods (two oppositely shifted edge samples, allowing the 10%
cadence tolerance) plus 1000 ppm drift; absolute camera clock origins are not
compared.

At the start and end of a recording, the exporter can extend a single
unambiguous mapping up to five seconds past the outer exact TTL fits. It
uses those exact edge pairs to estimate the relative rate of the two hardware
clocks. The extension stays within the verified clock and frame-counter
epochs, and stops at the first contradictory Line3 sample or when the
drift-adjusted clock error exceeds one tenth of a frame period. A matching
camera frame must actually exist; neither extension nor gap bridging creates
frames. The CSV's `alignment_method` column distinguishes `ttl`,
`gap_bridge`, `edge_clock`, and `reference` rows (blank when ungrouped).
The report counts `edge_extended_frames` separately. For an offline
comparison without edge extension, run the standalone matcher on a fresh
output directory with `--no-edge-extension`.

These are evidence checks, not claims about measured
hardware skew. No TTL, entirely periodic pulses, short runs or
ambiguous offsets can legitimately yield no groups. Inspect the per-camera
counts of gaps, duplicate/reversed IDs, invalid metadata and fitted edges;
successful file conversion does not certify synchronization.

## Verification, logs, and retry

Before creating output, the native schema check opens the summary of each
listed split and checks the selected channels' embedded definitions (including
nested types) against the installed definitions. Recorded type hashes, when
available, must match installed type support. A missing schema, mismatched
field or repeated underlying split file is fatal; use a build matching the
recorded schema, never rename a column to work around a mismatch. Comment
edits alone do not invalidate a ROS message definition.

The output contains `export_provenance.json`, timestamped logs and saved service
state, and the worker's `export_manifest.json`. Use `export_complete.json` to
identify a completed launcher export: it is published only after manifest
validation, exposure grouping and the offline stream audit. Interrupted or
failed exports retain an `EXPORT_INCOMPLETE` marker (an abrupt process or host
kill can leave `EXPORT_IN_PROGRESS`). A native manifest alone does not mean the
full workflow finished. Before reporting success,
`tt-export` compares complete/succeeded/failed totals and every selected topic
count against the original bag metadata. Deliberately omitted image counts are
recorded separately. This is count validation, not a complete independent decode
or CSV-content audit; retain the source and investigate any reported discrepancy.

`stream_integrity.json` reports Teensy header-time gaps and separate OptiTrack
received-counter and native-frame gaps, both for the whole recording and
during the task when boundaries were recorded. The two OptiTrack gap counts
can overlap and should not be added. New recorded runs also carry the
effective `task_config.json` and `task_closeout.json`. The CSV for
`/tabletop/task_detail` contains structured JSON records for each trial
attempt, accepted response and recorded watchdog interruption; the original
`/tabletop/task_event` topic remains available.

Keep the terminal open; progress is printed approximately once a minute.
Ctrl-C stops the export container before restoring acquisition services.
Rerun without `--output` for a fresh output path, or pass a **nonexistent**
`--output` path. Neither old segments, manifests, partial files nor scratch
spools are reused or overwritten. The workspace lock prevents concurrent
launcher exports. The legacy Python `rosbag_to_csv` CLI is retired.
Avoid resuming raw `unbag` CSVs: quoted log messages can contain newlines
that the legacy resume counter treats as rows. Raw `unbag` can exit zero
after a signal; check the native manifest or use `tt-export`.

## Measured performance (November 2026)

A native 406-second, 81.9 GB recording exported in 544 seconds to about 6.0 GB:
25 CSVs and 292,546 camera frames across 12 video segments. All 2,282,691 source
messages were accounted for, with zero conversion failures. Independent checks
covered CSV row counts, video packet counts, timestamp sidecars, and short
beginning/end decode samples. Recorded duplicate source timestamps remained
visible rather than being silently removed.

For a 60-second all-stream excerpt, NAS output with SSD scratch took 84 seconds,
versus 91.5 seconds with NAS scratch. All-SSD export plus verified copy to NAS
took about 85 seconds overall, so staging the final export on SSD did not help
that fixture. These are measured examples, not throughput guarantees.

A 2.77-hour, 2.03 TB session is projected to take roughly 4–6 hours, yielding
about 147 GB of output and about 67 GB peak scratch usage. Its full export has
not yet been completed; these figures extrapolate from the short-session tests.
The tested policy omits ten archived unmatched images while retaining their
metadata and all original recordings.
