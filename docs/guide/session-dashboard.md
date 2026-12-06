# Session Health Dashboard

The session-health dashboard occupies noVNC workspace 6. Its monitoring path
is passive. The sole control is the red **STOP ROBOTS** button, available only
while a Commander task is active. It cancels both active trajectory goals and
the task through the same shutdown path as Ctrl-C; it never starts cleanup or
other robot motion. This is a software stop, not a substitute for the physical
emergency stop.

Intentional shutdown is latched before controller cancellation. Expected
`ExecutionStoppedError` or pre-submission rejection during that shutdown is
treated as task cancellation, not a new fatal execution fault. The shared
latch also prevents a newly planned motion from starting after Stop. Real
UR safety faults retain precedence, and other execution failures remain
fatal. Ctrl-C uses this same immediate-stop ordering.

The dashboard starts with the normal Compose stack. Click **6** in noVNC to
open it. While a task is active it reports:

- elapsed task time and count of arrivals at the presentation pose (not necessarily successful reveals);
- real object misses (an object that still could not be presented after its one
  immediate retry);
- average ITI, measured from one arm beginning to leave the presentation pose
  to the next arm reaching its presentation pose;
- average full-lap time for each arm, measured from that arm beginning to
  depresent an object until the same arm next reaches presentation;
- stream state and recent rate for Teensy, EyeLink, both robots, OptiTrack, and
  all six FLIR cameras;
- synchronization-TTL integrity for every wired destination;
- exact post-startup DDS transport loss; and
- total, used, free, and percentage-used capacity of the configured recording
  drive.

The completed session remains visible, including its final counters, until the
next task starts. A small summary is stored as
`.tabletop_session_health.json` on the configured recording drive so it also
survives a dashboard restart.

## Operator stop

Click **STOP ROBOTS** once to cancel the active task and both robot trajectory
goals. The button reports `STOPPING...` while the request is pending, becomes
unavailable after the task ends, and does nothing when there is no active task.
If Commander is unavailable it reads `STOP OFFLINE` rather than pretending a
stop can be delivered. Keep the physical emergency stop accessible: browser,
network, ROS, and host failures can all prevent a software button from working.
Remote dashboard access uses noVNC's authenticated TLS endpoint; see the
[usage guide](../getting-started/usage.md) for login and CA setup.

## Reading stream and loss status

`LIVE` means every required component for that row arrived in the preceding
1.5 seconds. Robot rows require pose and wrench data; Robot 1 also requires its
digital-I/O stream. FLIR status requires both metadata and a recent nonzero
sample of actual encoded JPEG byte length. This is publisher evidence, not a
bag receipt, and the dashboard does not subscribe to images. EyeLink sample monitoring is enabled only between task
start and task end, so this always-running dashboard does not itself start an
EyeLink recording.

The loss column adds reported recorder DDS messages lost after task startup
to three source tallies: FLIR driver queue drops and failed publishes,
OptiTrack missing native frame numbers after a short reorder window, and
estimated missing EyeLink tracker samples. Robot and Teensy rows remain DDS
only. These are **combined diagnostic items**, not unique missing samples or a
disk-integrity check. DDS and source numbers are retained separately in the
saved dashboard summary. Source updates reuse the lightweight ROS log
subscription and cumulative counts recover after a missed update. FLIR uses
the synchronized driver's ROS logger with the camera name in each report;
the dashboard does not read the container logs. FLIR updates every five
seconds; EyeLink and OptiTrack about once per second while
streaming. Source totals are approximate near task boundaries. An asterisk means
the source tally is missing, stale, or partial (e.g., a driver counter reset).
A zero is not proof of complete data; use the post-session integrity checks.

## TTL rows

Teensy is the reference pulse source. The wired destinations are EyeLink,
Robot 1 digital input 3, Line3 on each of the six FLIRs, and the bounded
OptiTrack solenoid-marker detector. Robot 2 is intentionally unwired.
In a rolling minute, 20 distinct matched source pulses are required for
`INTACT`; fewer are `WAITING` during warm-up, then `MISS`. The ratio shown
is useful: 20/60 is evidence that pulses are arriving, not proof that none
were missed or that exposures were simultaneous.

## Recording-drive capacity

Capacity is read from `ROS_BAG_DIR` inside the dashboard container. Compose
mounts `ROS_BAG_DIR_MNT` there, so the displayed filesystem is the actual HDD
used for the session rather than the container's root disk. The banner turns
amber at 85% used and red at 95% used.
