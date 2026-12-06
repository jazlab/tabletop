# Hardware & Safety

Each device runs as its own ROS 2 node in its own Docker container. Because all
containers share the host network and IPC, they form a single ROS graph. See
[Architecture §3](../architecture.md) for the runtime topic/service graph.

## Devices

| Device | Node / driver | Role |
| --- | --- | --- |
| UR5e arm(s) | `ur_robot_driver` + `controller_manager` | motion execution (left/right) |
| Teensy 4.1 | micro-ROS agent ⇄ firmware | arm locks, safety laser, reward, smartglass pane, sync pulse, gloves |
| Flic buttons | `flic` node (scapy BLE sniffer) | subject response device |
| EyeLink | `eyelink` node | eye-gaze samples + smooth-pursuit action |
| FLIR cameras | `cam_sync` (SynchronizedCameraDriver) | hardware-synchronized video |
| OptiTrack | `optitrack_driver` (mocap4r2) | rigid-body poses |

For the one-time setup of the EyeLink and OptiTrack host computers (and the
network that connects them to the host), see
[Real Hardware Setup](../getting-started/real-hardware.md#eyelink-and-optitrack-computers).

The `flic` node opens the **host's** Bluetooth controller (`hci0` by default,
selected by its `device_id` parameter) rather than a device mounted into the
container, so that controller must exist and be free before the `real` profile
starts — see
[Real Hardware → Bluetooth adapter](../getting-started/real-hardware.md#bluetooth-adapter-flic-buttons).

MoveIt runs **in-process** inside the Commander (`moveit_py`), not as a separate
`move_group` node — planning is in-process; execution is dispatched to the UR
`controller_manager` action servers.

## Hardware synchronization

The Teensy emits a hardware trigger pulse wired to the FLIR cameras' input line,
so all cameras expose simultaneously. The synchronized driver estimates nominal
capture epochs from callback host times, while each camera's FrameID chunk is
used to detect skipped frames. Verify sync with:

```bash
ros2 run tabletop_rig system_check
```

FrameID is a per-camera counter, not a globally shared synchronization key.
Cameras can start with different, stable counter offsets, so corresponding
frames do not necessarily have equal numeric FrameIDs. Establish and validate
any per-camera offset from a known-good synchronized interval for each session
rather than assuming equality.

ROS header timestamps are non-decreasing but are not guaranteed to be unique or
identical across every camera frame. Under host scheduling jitter, adjacent
physical frames can receive the same estimated header timestamp and a later
frame can compensate with a larger timestamp interval, even while `camera_time`
and FrameID remain continuous. For offline analysis:

- New recordings: use `/cam_sync/<camera>/archive_frame`
  (`flir_camera_msgs/msg/ArchiveFrame`). Its color JPEG, native frame ID,
  camera time (ns), host callback time (ns), exposure-end line status, and
  independent validity flags all come from **one SDK exposure**. Frame ID zero
  and TTL low can both be valid. The SDK buffer is copied before the callback
  returns. Matched and unmatched live timestamps use the same encoder; the
  latter retain their host arrival header and are not evidence of simultaneity.
- Use multiple shared jittered TTL edges (Line3, bit 3 of `line_status`) to
  establish alignment; equal per-camera IDs, ROS headers, or a single edge
  are not sufficient. All participating cameras must actually receive the TTL.
  Leave ambiguous frames unmatched. Preserve raw records regardless.
- In legacy bags with separate pixel and metadata topics, timestamp joins
  with duplicate stamps or missing records are ambiguous. Do not present an
  occurrence-order guess as verified exposure identity.
- Retain the exact video timestamp sidecar (`header_stamp_ns`, `bag_time_ns`, and
  `pts_adjusted`) and the original MCAP data; video PTS may be adjusted to remain
  strictly increasing when source header stamps repeat.
- Validate camera alignment against the timing tolerance required by the
  experiment. A live fallback frame can still be aligned if independent
  native-clock and TTL evidence supports it; its ROS stamp does not prove it.

### Localizing FLIR losses

The synchronized driver emits one structured `[FLIR_PIPELINE]` line per camera
every five seconds using its existing status timer. Normal sessions retain it
in the driver log and recorded `/rosout`. For new recordings,
`/cam_sync/<camera>/archive_drop` additionally records the native ID (if
known) and reason for an incomplete SDK callback, invalid pixel extent, full
publisher queue, or encoder/publisher failure. These records describe driver losses:
they do not substitute for checking the frames actually received in the bag.
The live `meta`, `meta_unmatched`, raw, and compressed topics remain available;
the recorder selects only the bundled frame and exception stream for each
camera. The standard grid consumes `archive_preview`: at most 10 times per
second per subscribed camera the publisher reuses that frame's compressed
bytes. This avoids sending six full-rate JPEG streams to Python just to discard
most frames. A full-rate compatibility JPEG is sent only to explicit legacy
subscribers. The 1 Hz `archive_sample` is the byte length of an actual emitted
JPEG, not acknowledgement from the recorder.

Before relying on this format for new sessions, rebuild the camera messages,
both driver components and recorder/analysis consumers together, then verify
six-camera throughput, JPEG color, recorded ID continuity, and multiple
observable TTL edges per camera on a controlled test recording. A preflight
sample checks a decodable color JPEG with valid native fields, not the timing
offset, physical wiring, every subsequent frame, or intrinsic calibration.

For an offline CPU comparison, build `spinnaker_camera_driver` with
`-DBUILD_ARCHIVE_BENCHMARK=ON` and run its build-directory
`benchmark_archive` with six 1920×1200 BayerRGGB8 PGM files (one per camera).
It times the owned row copy, demosaicing, and quality-80 JPEG encoding on six
parallel camera workers, with no SDK acquisition, ROS serialization, or disk
writes. With six archived August 26 images and six i9-14900K performance cores,
two short runs processed 799 and 820 frames/s aggregate; individual cameras
exceeded 133 frames/s. Repeating a fixed scene is not evidence that a full rig
and recorder can sustain 720 frames/s under experiment load.

| Fields | Meaning |
| --- | --- |
| `sdk_received`, `sdk_skipped`, `sdk_incomplete`, `sdk_timeouts` | Cumulative SDK acquisition statistics. `sdk_skipped` is a gap between complete-frame IDs delivered by the SDK, not a claim about the physical cause. Incomplete frames can also contribute to those gaps; do not add the two counters as independent losses. |
| `callbacks`, `enqueued`, `queue_dropped` | Complete frames reaching the driver and accepted/rejected by its bounded input queue. A rising `queue_dropped` with flat SDK gap counters localizes losses to the driver queue. |
| `queue_depth`, `queue_limit`, `queue_peak`, `queue_peak_interval` | Current occupancy, configured limit, lifetime peak and recent five-second peak. |
| `published_main`, `published_unmatched`, `publish_failed` | Publication outcomes. Unmatched frames are preserved archival data, not queue drops. |
| `publish_wall_us`, `publish_cpu_us`, `publish_calls` | Cumulative time/count around timestamp matching, image construction, transport compression/publication and metadata publication. Thread CPU time excludes time descheduled or blocked; wall time includes both. These do not identify a particular codec function. |
| `*_max_interval`, `callback_age_us_max` | Recent/lifetime timing peaks. Callback age is SDK callback host time to start of driver processing, including callback preparation and queue delay; it is not an exposure timestamp or a pure scheduler-latency measurement. |

Lifetime counters reset when the camera object is recreated. Recent interval
peaks reset when logged. SDK and driver snapshots are collected sequentially,
so counts can differ transiently by in-flight frames. The counters themselves
use the existing queue mutex. The acquisition callback owns the pixel copy.
By default color conversion and JPEG compression run on the per-camera publisher
thread. Publishing timing adds two thread CPU-clock
reads and a short counter update per frame. Unit tests cover independent loss
counters, unmatched archival outcomes and interval-versus-lifetime peaks.

### Reusable per-camera FLIR JPEG encoder (opt-in)

The normal camera build includes the reusable codec; no temporary overlay is
needed. It keeps one worker per camera and reuses the libjpeg-turbo codec and
scratch buffers. It leaves the configured resolution, frame rate, JPEG
quality, queue size, and bundled native metadata unchanged. The OpenCV path
remains the default. Rebuild both FLIR driver packages together before
switching to this mode.

While the rig is idle, set `TABLETOP_FLIR_REUSE_JPEG=1` and
`TABLETOP_FLIR_ARCHIVE_WORKERS=0` in the TableTop `.env`, then recreate only the
FLIR service. Or try it without a persistent `.env` change:

```bash
TABLETOP_FLIR_REUSE_JPEG=1 TABLETOP_FLIR_ARCHIVE_WORKERS=0 \
  docker compose up -d --no-deps --force-recreate flir
```

The equivalent ROS launch argument is `archive_reuse_jpeg:=true`. A direct
libjpeg-turbo build with BGR support is required; invalid combinations are
rejected at startup rather than silently switching encoders. The driver reports
`reuse_jpeg=1` in `[FLIR_PIPELINE]`. Set `TABLETOP_FLIR_REUSE_JPEG=0` and recreate
FLIR to return to the original encoder. A short stationary NAS comparison
recorded 133,922 frames without drops using this codec; a longer moving run
still had occasional full-queue drops, so the setting is not a lossless guarantee.

### Shared FLIR JPEG workers (opt-in)

With no session or robot motion active, recreate **only** the FLIR service to
enable or disable the shared JPEG workers. The two FLIR driver packages must
be rebuilt first. The Compose default is `0` (the existing per-camera encoder).

```bash
TABLETOP_FLIR_REUSE_JPEG=0 TABLETOP_FLIR_ARCHIVE_WORKERS=8 \
  docker compose up -d --no-deps --force-recreate flir
# Roll back to the original per-camera encoder:
TABLETOP_FLIR_REUSE_JPEG=0 TABLETOP_FLIR_ARCHIVE_WORKERS=0 \
  docker compose up -d --no-deps --force-recreate flir
```

Workers use the unchanged OpenCV encoder, resolution and JPEG quality. The
publisher for each camera still decides timestamps and publishes in native
frame order. Work awaiting encoding, actively being encoded, or already
encoded but waiting for an older exposure all counts toward the original
per-camera queue plus its one publishing slot. An encoding failure is logged
as an `archive_drop`; it does not block the rest of that camera's stream.
`shared_archive_workers=1` in `[FLIR_PIPELINE]` indicates the mode is enabled;
the startup log reports the actual worker count. In this mode publisher wall
time includes any wait at the queue head; worker color/JPEG CPU time is added
to the publisher-thread CPU total. The individual `[FLIR_STAGE]` measurements
continue to measure each stage where it runs.

Qualify with six-camera NAS recording and normal experimental lighting before
using the pool for full tasks. Compare source queue drops, saved frame IDs,
Teensy receipt gaps, and controller loop overruns. A successful recording with
both arms stationary does not establish controller performance during motion.
In the 2026-12-05 stationary A/B and B/A tests (about 84 recorded seconds
per mode), the pool eliminated driver queue drops. One pool trial still lost
69 camera frames in a DDS burst at recorder startup; the other saved every
frame in the observed native-ID spans. The baseline lost 138 frames at the
driver queue. The idle controller reported 14 overruns with the pool versus
4 without it during the saved recordings. Leave the pool off for normal use
on this rig unless a later qualification rules out this timing regression.

For load diagnosis, compare camera counters with `/proc/<pid>/task/*/schedstat`,
CPU utilization, recorder losses and NAS network throughput. Keep simulations
off the real ROS domain. The commissioning test used a private-network
planning-only container, a read-only workspace, no hardware devices, and
`ROS_DOMAIN_ID=197`; the separate recorder launched only `rosbag.launch.py`,
never Commander or a task. A dark scene compresses more cheaply and writes
less data, so repeat qualification with normal experimental lighting before
extrapolating its results to a real session.

The 2026-11-14 diagnostic test reproduced **1,806** missing frame IDs in the
saved MCAP, exactly matching **1,806 driver input-queue drops**, with zero SDK
skips/incompletes. NAS-only and intermittent-planning phases had zero drops;
continuous single-arm planning had 11, and simultaneous two-arm planning had
1,795. No camera queue or planner-count setting changed. The test identifies a
reproducible CPU/scheduling bottleneck, but does not prove the same allocation
of losses retrospectively for sessions that lacked these counters. The dark
scene also meant only about 26–28 MB/s of NAS writes, versus about 203 MB/s in
the preceding real task, so it was not a new full-bandwidth NAS qualification.
Keep normal-lighting, full-rate acquisition in the next acceptance test.

## Safety interlock

The Teensy firmware publishes `teensy/sensor` (a `TeensySensor` message) at a
configurable rate. The `TeensyInterface` inside the Commander gates every robot
motion through `safe_to_execute`, which requires the safety conditions to hold
continuously for a configured time and the sensor message to be fresh.

!!! warning "Arm-lock check is off by default"
    By default `safe_to_execute` enforces **only** the safety laser
    (`is_safety_laser_broken`). The arm-lock check (both arms seated in the
    restraints) is gated by the `safe_to_execute.require_arm_locks` parameter in
    `commander.yaml`, which defaults to `false` — so the arm-lock state the
    firmware publishes is **not** enforced unless you set
    `require_arm_locks: true`. Enabling it is a safety-relevant decision; the
    laser-only default preserves the rig's historical behaviour. The mechanism
    that holds / detects the hands (currently a button per hand, not a physical
    lock) is being reworked — see [Known Issues](../known-issues.md).

Standard firmware reads the active-low left-hand sensor on Teensy pin 36 and the
right-hand sensor on pin 39. Its wired response-button input is disabled. A
`tt-build microros --button-pin <pin>` bench build temporarily enables that
response input and forces any hand-lock feedback sharing the selected pin to the
fail-safe `unlocked` state.

## Firmware

The Teensy micro-controller firmware lives under
`src/microros/` and is built with PlatformIO (not colcon):

```bash
tt-build microros
```

The Teensy firmware implements the `tabletop_interfaces` services (`SetArmLock`,
`SetReward`, `SetSolenoid`, `SetSmartglass`, `Ping`) and publishes
`TeensySensor`. When changing it, keep the micro-ROS executor handle counts (and
`colcon.meta`) in sync with the number of entities. When in doubt, unplug and
replug, then re-run `tt-env-gen` so Docker re-mounts the device.
