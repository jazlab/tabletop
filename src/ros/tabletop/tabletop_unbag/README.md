# tabletop_unbag

A generic ROS 2 bag (MCAP) → CSV / image / video exporter, written in C++. It is a port
of the Python `tabletop_rig.utils.rosbag` module, but runs as a standalone,
dependency-light executable (`unbag`) with no Python / pandas / rclpy at
runtime, and is built to stream very large bags without exhausting memory.

It is **one-pass and multithreaded**: one sequential bag read feeds one consumer per ordered CSV/video topic and a shared image worker pool. CSV rows are written to compact temporary spools while their full column union is discovered, then materialized without rereading the MCAP. Bounded queues keep peak memory stable and apply back-pressure to the reader.

## What it does

Given a *bag directory* (the directory that holds the `.mcap` files and
`metadata.yaml`), `unbag` writes one output per topic into an output directory
(by default `<parent of BAG_DIR>/unbag`):

* **Normal messages** are flattened into a per-topic CSV
  (`/eyelink/sample` → `eyelink_sample.csv`). Any message type works — there is
  no per-type code. Nested submessages become dot-separated columns
  (`pose.position.x`) and array / sequence elements become bracket-indexed
  columns (`name[0]`, `position[2]`). Every row carries a `bag_time_ns` column,
  and the columns are the union of every field seen across the topic's messages
  (shorter messages leave trailing columns empty).
* **Image topics** (`sensor_msgs/msg/Image`,
  `sensor_msgs/msg/CompressedImage`) are decoded and saved as image files under
  a per-topic subdirectory (`<topic>/<sec>_<nanosec>.{jpg,png,tiff}`). The `sec`
  and `nanosec` fields are zero-padded to a fixed width (10 and 9 digits) so the
  files sort chronologically under a plain lexicographic sort. When more
  than one frame shares a header stamp (e.g. synchronized cameras), the extra
  frames are kept under a zero-padded suffix
  (`<sec>_<nanosec>_<NNN>.<ext>`) assigned in bag-receive order, so no frame is
  lost and the files still sort chronologically. `--image-format` controls the
  output file format.

* **Direct video mode** (`--handlers video`) decodes and demosaics camera frames directly into H.264 Matroska segments without millions of intermediate image files. Each segment has a sidecar with exact header and bag timestamps in nanoseconds. The video is a lossy proxy; the original MCAP preserves the recorded messages, not necessarily lossless sensor pixels.

## Usage

For normal session exports use **`tt-export SESSION`**: it reserves fresh
output and scratch directories and performs offline relative exposure grouping
for bundled FLIR streams. `unbag --check-schemas-only BAG_DIR` inspects
embedded MCAP schemas across every split without creating outputs. Missing
schemas, incompatible definitions/hashes and repeated split files (including
links to the same inode) are rejected before handlers open files.
`flir_camera_msgs/msg/ArchiveFrame` is decoded as video by default or with
`--handlers video`; its JPEG is never flattened to CSV. The timestamp sidecar
preserves camera frame ID, native time, host arrival, exposure-end line state,
validity flags, brightness, exposure and gain. Existing ArchiveFrame video
outputs cannot be resumed. Legacy Image/CompressedImage topics retain their
handlers, without inferring pixel identity from duplicate header stamps.

```bash
# Unbag everything into <parent of BAG_DIR>/unbag
ros2 run tabletop_unbag unbag /path/to/session/bag

# Choose the output directory
ros2 run tabletop_unbag unbag /path/to/session/bag -o /path/to/out

# Only the CSV handler (skip image topics), or only the image handler
ros2 run tabletop_unbag unbag BAG_DIR --handlers csv
ros2 run tabletop_unbag unbag BAG_DIR --handlers image --image-encoding mono8

# One-pass CSV plus timestamped H.264 videos (NVIDIA exporter profile)
ros2 run tabletop_unbag unbag BAG_DIR --handlers csv video \
  --video-codec h264_nvenc --video-quality 28 --minimum-free-gb 100

# Save every image as PNG (lossless) instead of keeping the source format
ros2 run tabletop_unbag unbag BAG_DIR --handlers image --image-format png

# Restrict / exclude topics (mutually exclusive)
ros2 run tabletop_unbag unbag BAG_DIR --topics /joint_states /predicted_markers
ros2 run tabletop_unbag unbag BAG_DIR --exclude-topics /rosout

# Re-run from scratch instead of resuming
ros2 run tabletop_unbag unbag BAG_DIR --overwrite
```

Handler-specific options are namespaced by handler (`--csv-*`, `--image-*`) so it
is clear which handler each one affects; run-wide options have no prefix.

**Common options**

| Flag | Description |
| --- | --- |
| `BAG_DIR` (positional) | Directory containing the bag's `.mcap` files and `metadata.yaml`. Required. |
| `-o, --output-dir DIR` | Where to write outputs. Default: `<parent of BAG_DIR>/unbag`. |
| `--minimum-free-gb N` | Refuse to start below this destination free-space threshold (default 20; 0 disables). |
| `--handlers H [H ...]` | Handlers to enable (`csv`, `image`, `video`). `video` and `image` are alternatives for image topics. Default: `csv image`. |
| `--topics T [T ...]` | Only unbag these topics. Mutually exclusive with `--exclude-topics`. |
| `--exclude-topics T ...` | Unbag all topics except these. Mutually exclusive with `--topics`. |
| `--overwrite` | Delete previously unbagged output for the selected topics before writing. Without it legacy handlers may resume; bundled camera videos require fresh outputs. `tt-export` never passes this flag. |
| `--jobs N` | Worker threads in the shared image-decoding pool (default: number of hardware threads). Each CSV topic additionally runs on its own consumer thread. |
| `--opencv-threads N` | Threads OpenCV uses internally per image decode (default `1`). We already parallelize across images via `--jobs`, so `1` avoids oversubscribing cores; `0` lets OpenCV choose. Tune against `--jobs` for your machine. |
| `--storage-id ID` | Storage plugin override. Default: inferred from `metadata.yaml`; if that file is missing the bag is reindexed first and the id read back from the rebuilt metadata, then falling back to the installed default plugin (`mcap` on a stock Jazzy install). |
| `-v, --verbose` | Log the handler chosen for each topic, topics skipped, and per-topic success/failure counts in the end-of-run summary. |

**`csv` handler options**

| Flag | Description |
| --- | --- |
| `--csv-batch-size N` | Rows buffered in memory before flushing to disk (default 1000). |
| `--csv-spool-dir DIR` | Temporary binary spool directory. Put this on a fast filesystem separate from a large source/output HDD to avoid read/write contention; default is a hidden directory under the output. |

**`image` handler options**

| Flag | Description |
| --- | --- |
| `--image-encoding ENC` | Target *color* encoding for decoded images (default `bgr8`; e.g. `rgb8`, `mono8`). |
| `--image-format FMT` | Output *file* format: `keep` \| `png` \| `jpg` \| `tiff` (default `keep`). `keep` preserves the source container (a `CompressedImage` keeps its compression, a raw `Image` is written as PNG); a specific format applies to every image topic (`png` avoids a lossy re-encode of compressed Bayer topics). |

**`video` handler options**

| Flag | Description |
| --- | --- |
| `--video-codec NAME` | FFmpeg encoder (default `h264_nvenc`; use `libx264` as a CPU fallback). |
| `--video-quality N` | Constant-quality setting, 0–51; lower is higher quality (default 28). |
| `--video-fps N` | Nominal frame rate (default 120); per-frame timing comes from timestamps. |
| `--video-segment-seconds N` | Atomic/resumable segment duration (default 300 seconds). |

The storage plugin is inferred from the bag's `metadata.yaml`; if that file is
missing or corrupted it is rebuilt with the rosbag2 reindexer and the storage id
read back from the result. `--storage-id` is only needed when that inference is
unavailable or wrong (and seeds the reindexer when no metadata exists). There is
no `--serialization-format` flag: the reader determines each message's input
serialization from the per-topic metadata, and the converter always targets CDR
for the deserializers, so the format is not something the user picks.

After the write pass, `unbag` prints a one-line summary of how many messages were
successfully unbagged versus dropped (a decode/flatten/write failure), with a
per-topic breakdown for any topic that had failures (and for every topic under
`--verbose`). Failures are usually all-or-nothing per topic, so a partial count
is a useful signal that something is off with that topic.

## Architecture

Each message type is routed to a **handler**. Handlers live in `handlers/` and
derive from `MessageHandler` (`handlers/handler.hpp`); a small dispatch in
`unbagger.cpp` picks, per topic, the first handler that claims the message type
(the image handler is checked before the CSV catch-all). Adding support for a
new output type is a matter of adding a handler and registering it.

```text
include/tabletop_unbag/
├── options.hpp            # UnbagOptions, TopicInfo
├── progress_bar.hpp       # tqdm-style progress bar (header-only, no deps)
├── concurrent_queue.hpp   # bounded blocking queue (reader <-> workers)
├── unbagger.hpp           # unbag(): metadata inference + dispatch + the passes
└── handlers/
    ├── handler.hpp        # MessageHandler base (the handler lifecycle)
    ├── csv_handler.hpp
    ├── image_handler.hpp
    └── video_handler.hpp
src/
├── main.cpp               # CLI
├── unbagger.cpp           # orchestration + the threaded pipeline
└── handlers/
    ├── csv_handler.cpp    # flattening + pandas-compatible value formatting
    ├── image_handler.cpp  # cv_bridge / Bayer decode (thread-safe, atomic writes)
    └── video_handler.cpp  # direct H.264 segments + exact timestamp sidecars
```

### The handler lifecycle (one bag pass, bounded, resumable)

The orchestrator prepares every handler, then reads the selected MCAP topics once. CSV handlers flatten each message into a compact binary spool while learning the complete column union. Image or video handlers consume their messages concurrently during that same read. After the reader and bounded queues drain, CSV spools are materialized into the same byte-compatible per-topic CSV format and removed.

Video mode writes five-minute Matroska segments by default. A segment and its timestamp sidecar are first written as `.part` files and atomically renamed only after the encoder and muxer finalize them. A restarted export counts completed sidecar rows, skips those source frames, removes incomplete parts, and continues at the next segment.

Every completed run atomically writes `export_manifest.json`. Expected, succeeded, and failed counts are recorded for every selected topic; any mismatch or decode/write failure returns a nonzero process status.

### Parallelism and back-pressure

A bag is read once by a single reader thread (rosbag2's reader is
sequential), but the per-message work is fanned out:

* **Across topics.** Each CSV topic gets its own bounded queue and consumer
  thread, so different topics' files are flattened and written concurrently.
  Rows stay in bag order because a topic's messages flow through one FIFO queue
  to one consumer.
* **Across messages, for images.** Image messages from every image topic go to a
  single shared queue drained by a pool of `--jobs` worker threads. Each image is
  decoded, demosaiced and encoded independently and written to its own file, so
  this scales across cores — and image transcoding is by far the most expensive
  part of unbagging a camera-heavy bag. (CSV rows are *not* parallelized within a
  topic: they share one file and must stay ordered, and CSV work is cheap enough
  that one thread per topic already keeps up with the reader.)

The queues are **bounded**, which does double duty: it caps memory (the reader
cannot race ahead and buffer the whole bag), and it makes the reader
self-throttle to the slowest consumer — when the image pool is saturated the
reader simply blocks on `push()` instead of piling up work.

Shutdown is the same on success and on Ctrl-C. A `SIGINT`/`SIGTERM` handler sets
a stop flag; the reader stops, closes the queues, and the workers drain whatever
is already queued and exit before the handlers flush and close. Image files and
video segments are published atomically. Completed video segments resume
without re-encoding; a restarted CSV export rebuilds its temporary spool from
the read-only source so it can safely reproduce the complete column union. The
input bag is opened read-only and is never written to.

### Generic flattening

The Python version relies on rclpy's dynamically generated message classes and
`get_fields_and_field_types()`. C++ messages are statically typed, so the CSV
handler instead loads the `rosidl_typesupport_introspection_cpp` description of
each type at runtime and reads the CDR payload directly with Fast CDR (ROS 2
serializes messages as PLAIN_CDR / XCDRv1). This is RMW-independent (it does not
go through `rmw_deserialize`), so it works regardless of the active middleware.
Values are formatted to match pandas' `to_csv` output: shortest round-tripping
floats with a trailing `.0` on integral values, `True`/`False` for booleans, and
RFC 4180 minimal quoting for strings.

### Image decoding

Color conversion goes through **cv_bridge** for uncompressed `Image` messages
and for non-Bayer `CompressedImage` messages, so any target encoding cv_bridge
supports works (set with `--image-encoding`). The one case cv_bridge cannot
handle is a **compressed Bayer** image: the FLIR cameras JPEG-compress the raw
single-channel Bayer mosaic (format e.g. `bayer_rggb8; jpeg compressed
bayer_rggb8`), and cv_bridge infers a compressed image's encoding from its
channel count, so it would mistake the mosaic for `mono8` and never demosaic.
For that case the handler parses the `format` string and demosaics with the
Bayer-aware OpenCV conversion codes (ROS and OpenCV name Bayer patterns from
opposite corners, hence the swapped-looking codes). Uncompressed Bayer is fine
through cv_bridge, which knows the source encoding from `msg.encoding`.

### One intentional difference from the Python version

The Python flattener expands variable-length sequences but, due to a quirk of
its `sequence<...>` type-string check, collapses **fixed-size primitive arrays**
(e.g. `CameraInfo.k`, a `float64[9]`) into a single column holding a numpy
string like `[600. 0. 320. ...]`. This port expands fixed-size arrays the same
way as sequences (`k[0]..k[8]`), which is the more useful and presumably
intended behavior. All other CSV output is byte-for-byte identical to the Python
converter (verified by diffing both on the same bag).

## Building

```bash
tt-build colcon -p tabletop_unbag
# or, directly:
colcon build --packages-select tabletop_unbag
```
