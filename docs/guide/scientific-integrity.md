# Capture and export: interpreting the checks

**At task shutdown** the robots stop independently of the dataset checks.
The recorder closes the bag after finalizing the session-owned EyeLink EDF.
`session_integrity.json` then checks counts and samples a bounded number of
actual bundled FLIR records from the first and last MCAP splits. It checks JPEG
decodability, native-field validity, observed ID span against bag count, and
reported camera drops. A clean *sample* is not a pass for the entire archive.
An unavailable index, short read or timeout is unverified, not clean. Two
equal counts never prove the same exposures were saved. Frames before the
first recorded ID or after the last cannot be inferred from the bag alone.

**After shutdown** the low-priority EyeLink conversion decodes the EDF. Look
in `eyelink_conversion.json` at **both** conversion status and coverage.
Coverage compares native sample timestamps and sample count against the
tracker source report and looks for holes. Missing gaze in a valid timestamped
sample (blink, no subject) is different from a missing sample. An older
capture without tracker-time endpoints cannot receive a verified-coverage
result. `input_raw` preserves the electrical input; `sync_active` is the
logical pulse (default mask 0x20, active low). Use its false→true transition.

**Full offline camera check:** use the normal [export](offline-export.md)
or, in a rebuilt ROS environment with the session mounted, run:

    python3 -m tabletop_rig.utils.session_integrity /bags/SESSION --full-archive

The latter writes `session_integrity_full.json` without altering the bag.
It reads and decodes every bundled JPEG, checks native fields and counts
unique IDs without assuming arrival order. A repeated ID can mean a duplicate
or camera reset; inspect it before interpreting a gap as lost frames.
Both operations read potentially terabytes: run while the rig is idle.
The six-camera wiring and physical exposure simultaneity still need a bench
check. Software checks alone cannot establish either.

**Known validation limit:** a stationary recording on December 3, 2026 passed
camera and robot-telemetry preflight, but 193 of 18,715 expected FLIR frames
were missing inside the recorded native-ID spans (~1.0%). The driver reported
190 full publisher-queue drops throughout the 26-second recording. This is
not a lossless recording configuration yet. Repeat the six-camera check under
the intended workload before relying on it for long experiments.

**OptiTrack:** join `/optitrack/frame_identity` to `/markers` or
`/rigid_bodies` by the shared header stamp and received counter. Use
`native_frame_number` to detect source discontinuities, not the local
`frame_number`. On USB systems the corrected header can reflect Motive's
data-received time if camera mid-exposure timing is unavailable. Neither the
counter nor the header is proof that every exposure arrived.

**UR robots:** physical joint-state `effort` values are motor currents (A);
the separately recorded end-effector wrench has forces in N and torques in N·m.
See also [gaze calibration](pupil-corrected-gaze.md) and
[task and TTL status](session-dashboard.md).

## Audit changes at a glance

The numbers refer to the 25-item TableWare bug list. These changes apply to
new acquisitions or new exports; they do not restore data missing from past
sessions.

| Items | What to look for |
| --- | --- |
| 1, 23 | [Laser protection](manipulation-reliability.md#laser-interruption-and-ur-controller-restoration): host heartbeat loss latches a stop for both arms; firmware timestamps and qualifies an edge from one coherent snapshot. |
| 2–4, 8, 15 | One owned color image and its native metadata per archive record, explicit known drops, bounded shutdown sampling, and [offline exposure groups](offline-export.md#offline-exposure-groups). Ambiguous groups stay blank. |
| 5, 19, 20 | [Dashboard](session-dashboard.md): recorder counters are session-scoped; TTL requires 20 distinct matched pulses in a rolling minute; FLIR status requires recent encoded-byte evidence. |
| 6, 13, 25 | Session-owned EyeLink recording is independent of viewer subscriptions. The post-close EDF decode checks sample coverage. New standalone CSVs retain the raw input and distinguish electrical level from logical pulse onset. |
| 7, 11, 21, 22 | Normal [export](offline-export.md) always uses new output/scratch directories; it checks split identity and the schema of selected messages before decoding. The legacy Python bag exporter is deprecated. |
| 9, 10 | Native OptiTrack frame number is distinct from arrival count. Robot joint current (A) is distinct from the wrist force/torque measurement. |
| 12, 14, 16, 18 | Use the [pupil-corrected gaze workflow](pupil-corrected-gaze.md). Old gaze outputs distinguish held-out vs. all rows and use true 3D RMSE. The legacy aligner, checkerboard calibration tool and old gaze preprocessor are deprecated, not retroactively corrected. |
| 17 | Pursuit records rig geometry, marker selection and the LED offset; the alignment artifact records the applied transform, offset and selected marker-array slots. A slot is not a persistent Motive marker ID. |
| 24 | Pose arrival, reveal command, and trial/session outcomes are separate events. A reveal command is not a sensor measurement of glass transparency. See [task events](tasks.md). |

## First use on a rig

1. During a maintenance window, with tasks stopped and the arms secured,
   rebuild the ROS workspace including external modules (`tt-build colcon --all`,
   not just the default tabletop-only build). The synchronized FLIR driver,
   recorder, exporter and camera preview/dashboard need compatible packages;
   the OptiTrack driver adds a companion ROS message.
2. Deploy the matching Teensy firmware through the normal
   [firmware procedure](../getting-started/setup.md). This is a separate,
   deliberate USB flash. Restart affected services only while the rig is idle.
3. Before allowing motion, record a short **no-motion** session with all six
   cameras on the shared trigger, observe each Line3 input change, and export
   it. Check six streams, native IDs, valid color JPEGs, and which exposures
   actually received supported group IDs. An ambiguous match must be blank.
4. Validate heartbeat loss and beam interruption separately with actuation
   inhibited under the lab's safety procedure. Both robot commands must be
   inhibited on heartbeat loss. The software watchdog is not an independently
   rated safety interlock, and offline tests do not measure physical stopping time.
