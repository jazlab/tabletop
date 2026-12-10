# Long-running manipulation reliability

The right shoulder-pan/base joint now has a 2.4 rad/s velocity ceiling in
`joint_limits.yaml`. Other joints retain their velocity limits, and all joints
retain the 14 rad/s² acceleration ceiling. Normal trajectory post-processing
retimes cached geometry and new plans using these model bounds. Planning
validation and the final controller-send check reject right-base waypoint
velocities or segment displacement rates that exceed the loaded bound (allowing
1e-3 rad/s numerical tolerance), including trajectories passed to `execute()`
directly. The check rejects missing derivatives, non-finite values, or invalid
timing. It does not change protective-stop detection or automatically clear a
robot fault. This is a tracking-headroom mitigation; physical validation still
requires an operator-run test.

The older `big_object_6` presentation-entry and presentation-exit 0.75
velocity multipliers have been removed from the default Commander config.
These motions use normal request scaling and the same 2.4 rad/s right-base
limit as other objects, without stacking a second reduction to 1.8 rad/s.
Cached paths are still retimed before use; no cache deletion is necessary.

This page documents the long-running manipulation reliability and safety
changes. It is both an operator guide and a record of the behavior that differs
from the earlier implementation.

The overall policy is:

- validate mount-specific kinematic branches in simulation before hardware use;
- keep successful motion paths fast and direct;
- recover bounded, planning-only failures without losing an object;
- recover laser stops only after the physical and UR-controller state are safe;
- stop both arms on a real execution or UR safety fault whose state is uncertain.

## Manipulation preflight

`tt-preflight` performs a planning-only commissioning pass over the physical
object grid. The search is hard-disabled in real mode: it cannot execute a
trajectory on hardware.

For each reachable mount, preflight:

1. deterministically enumerates distinct PRE_FETCH inverse-kinematics branches;
2. filters joint-limit and collision-invalid representatives;
3. plans the complete chain from IDLE through PRE_FETCH, attach, clearance, and
   FETCHED while applying the same temporary collision allowances as runtime;
4. models the object attachment in the planning scene for attached-object
   segments;
5. rejects excessive per-waypoint joint wrapping;
6. requires the selected branch to pass three consecutive full-chain replans;
7. records the shortest valid branch and the reason an unavailable object
   failed.

The report is checkpointed after every object, so an interrupted run can
resume. Results are reused only if a SHA-256 fingerprint still matches the
object pose, grid index, arm, joint set, Cartesian manipulation goals, fetched
goal, collision allowances, planner chain, and relevant planning parameters.
Moving a mount or changing those settings therefore makes the result stale
instead of silently reusing it.

Run and inspect preflight with:

```bash
tt-preflight run
tt-preflight results
```

After reviewing a fresh report, create ignored hardware-run configurations:

```bash
tt-preflight prepare-real
```

This produces a two-trial smoke test, a finite all-accessible test, and a
long-running configuration under `.cache/tabletop/`. Real startup accepts only
a `mock_planning_only` report, requires an explicit `allow_real_use` setting,
rechecks every fingerprint, installs only compatible PASS branches, and removes
unavailable, stale, or missing objects from the trial generator. It refuses to
start if preflight leaves either arm with no objects.

A separate mock-cycle harness can execute complete fetch/return cycles and
exercise recovery branches without allowing real mode.

## Planning and trajectory execution

The motion path changes are deliberately concentrated in planning and failure
handling; successful paths retain their configured velocity scaling.

- The default planning-attempt limit is five instead of three. FETCHED and the
  recovery waypoint also receive five attempts.
- If normal PRE_FETCH or FETCHED planning is exhausted, the arm gets one
  stage-level recovery. PRE_FETCH transits through the configured SRDF `idle`
  state; FETCHED first moves the attached object through a configured
  outward/upward clearance pose. The original stage is then tried once more.
- A failed POST_FETCH plan may still skip directly to FETCHED, while preserving
  a state from which the object can be returned if execution is interrupted.
- Cached trajectories are collision-validated against the current scene before
  use. Invalid candidates are rejected individually, with normal planning used
  when necessary.
- Time-parameterized output is revalidated after TOTG/Ruckig processing, so the
  exact trajectory submitted to a controller—not only the planner's geometric
  path—must remain valid.
- Collision padding participates in the planning-scene fingerprint, preventing
  cache reuse after padding changes.
- MoveIt planning and validation are serialized across the two arms because
  MoveItPy shares native planning-scene state. Controller execution remains
  concurrent.
- A joint-position PRE_FETCH override is not reused as POST_RETURN; return uses
  the normal Cartesian goal and avoids invalid reverse-branch assumptions.
- Normal returns skip the unnecessary final IDLE pose. This removes a long
  extra motion without changing fetch, presentation, unpresentation, or return
  velocity scaling.
- Every UR joint uses a `14.0` rad/s^2 acceleration ceiling while retaining
  its normal velocity limit. Ruckig smoothing remains disabled by default, as it
  was in the stable 16 rad/s^2 configuration. One repeatable right-arm transit—
  `IDLE` to `PRE_FETCH` for `small_object_26`—uses full velocity with a `0.857142857`
  acceleration scale, for an effective 12 rad/s^2 ceiling on only that motion.

## Trial-level recovery and object availability

Planning recovery is bounded at two levels:

- A manipulation stage has the single conditional recovery described above.
- If a trial still exits because of planning errors only, the exact same trial
  is restarted immediately once. It is not moved to the back of the queue.

If that immediate retry also fails, the trial reports failed feedback and the
experiment continues. The object is not blacklisted and remains eligible for a
later normal trial. Controller, execution, and safety failures are not treated
as planning misses and do not enter this retry path.

## Laser interruption and UR controller restoration

The Teensy laser signal is fail-safe. Its presentation-region safety scope
starts as soon as an arm acquires the region, before the move from `FETCHED`
into the presentation pose begins. It remains active while the object is
presented and until the arm successfully completes its move back out of the
region. If the signal becomes unsafe during any of those motions, Commander
stops the affected UR external-control program once; the 100 Hz sensor stream
cannot repeatedly flood the stop service. Fetch and return motions that are
confirmed to be outside the presentation region are unaffected.

During task startup, Commander blocks outgoing robot commands (including UR
dashboard recovery) while it checks poses, recorder readiness and cached
object paths. In this phase only, a Teensy receipt gap of **one second** is
fatal. After preflight it rechecks the pose when applicable and requires a
new, clear sample **generated after preflight** with source and receipt ages
below the motion deadline. A buffered old sample cannot release the robots.
Only then does it switch to the 100 ms deadline and start controller recovery.
Recorded trials still require this launch's combined recorder pass and a
live EyeLink subscription. A missing stream, stale report or operator stop
does not release a trial.

Loss of the sensor stream is different from a reported beam break. Commander
waits for a fresh `/teensy/sensor` sample **before** startup dashboard recovery.
From handoff through recovery and all task motion, a gap of `teensy_interface.safe_to_execute.max_sensor_delay`
(0.1 s by default), measured from receipt on the host's monotonic clock,
latches a fatal session fault **for both arms, in every region**. A watchdog
independent of ROS callbacks and the task loop cancels controller goals and
requests both real UR programs to stop. Resumed traffic does not authorize a
retry. Inspect the stream and the robots before explicitly restarting
Commander. A stop request is not proof of a physical stop.

### Opt-in supervised watchdog recovery test

`watchdog_recovery_test:=true` is for recorded, supervised real-rig tasks with
independently verified and approved hardware safeguards on both arms. It
also requires independent containment of fetch and return motion if the PC,
Teensy, or their communication fails. It does not change the default. After
startup, a 300 ms Teensy receipt gap holds new motion and stops active
presentation trajectories (including approach, final positioning, and departure)
and object resets, including resets during between-trial cleanup.
An already started, independently contained fetch or return
outside the presentation gate can finish during a recoverable hold. Shared
`plan_and_move` calls with a fixed target can replan if the manipulation state,
modeled attachment, and presentation gate still match the original command.
Timed or preplanned paths, relative targets, and interrupted contacts without a
verified checkpoint do not use this fallback. A gap during an unsupported
operation, an unconfirmed goal, or a failed watchdog
recovery instead requests a stop on both arms, blocks new motion, and keeps
the recorder open until the operator ends the session.
Independent faults such as a real UR safety stop still take the normal fatal
path.

The recorder stays active during the recovery hold. The reference pulses
normally continue, but a Teensy reconnect resets that output. If pulses are
missing, the test asks the Teensy to enable them again and verifies a new
reported onset before releasing the hold. The missing interval cannot be
recovered. `/tabletop/task_detail` records holds, restores and resumes,
with the active attempt IDs and any observed beam re-breaks during the hold.
`watchdog_restart_blocked` records why motion stayed inhibited. Any
allowed fetch or return must finish, the stopped arm's program must confirm
stopped and its old goal must be terminal, and fresh joint telemetry must
show standstill in both arms. Only then does the continuous one-second clear
interval start. Only stopped arms with a supported interrupted step can replay the already-loaded
External Control program. Recovery never unlocks or resets UR safety, and an
unaffected arm's program is not stopped or replayed. The interrupted step replans
with the cache disabled and verifies the new trajectory starts at the
measured joint positions. A cleanup reset interrupted on its way to the
fixture replans to the reset start. If the reset itself was interrupted,
recovery requires the same planning-scene attachment and its saved reset-start
checkpoint. It replans to that checkpoint and runs the full reset before
continuing cleanup. It does not replay the trial. The 300 ms receipt deadline
stays active for the opt-in session. Each later hold must independently verify standstill and a
new one-second clear interval; the separate 100 ms freshness check for
recovery evidence is unchanged.
Use the physical stop controls if needed. Ctrl-C and the dashboard Stop
cancel recovery and never authorize a new trajectory.

Firmware qualifies a continuously broken level at a sensor tick using one
interrupt-protected snapshot of the onset, state, and current microsecond
counter. An unqualified pulse cannot change the published last-break time.
An onset across counter rollover uses unsigned elapsed time; once qualified,
a held break stays broken until a clear edge. Qualification timing and beam
polarity have not changed.

Recovery now follows this sequence:

1. lock the arms and wait until all configured safety conditions are
   continuously valid for `teensy_interface.safe_to_execute.required_time`
   (currently **0.5 seconds**);
2. record the current laser-break generation;
3. verify the UR external-control program and reset/replay it if needed;
4. verify controller readiness again;
5. verify that safety is still valid and no newer laser edge occurred;
6. reapply the safety gate immediately before the motion retry.

An interrupted entry or exit retains both the presentation-region lease and
the safety scope. After the stable-clear and controller-restoration sequence,
the existing interruption handler retries the interrupted motion from the
measured robot state. The scope is released only after a successful exit;
planning failures before entry motion release it immediately.

Raw laser edges are recorded for both arms even when neither arm has an active
trajectory. This closes the race in which the beam could be broken while the
UR program was being restored and the event would otherwise be forgotten after
the beam cleared.

If a newer break occurs during restoration, the newly restored program is
stopped and the full recovery cycle restarts after another stable-clear period.
At most `interruptions.max_controller_recovery_attempts` cycles are allowed
(currently five) for one interruption. Holding the beam broken does not consume
attempts; the system simply waits. Exhausting the limit latches a rig-wide fault
instead of retrying indefinitely.

A later, successfully separated laser event gets a fresh recovery allowance.
Explicit reset/service exceptions can still fail immediately rather than
consuming all five readiness cycles.

## Fatal safety faults and Ctrl-C

The following UR safety modes are treated as fatal for the complete dual-arm
session: protective stop, safeguard stop, system or robot emergency stop,
violation, fault, automatic-mode safeguard stop, and three-position-enabling
stop when supplied by the driver.

A non-laser execution error on real hardware is also fatal because the measured
arm state can no longer be assumed to match the planned state. Commander latches
the first fault, cancels both active goals, stops both UR programs, prevents
automatic cleanup motion, and requires explicit operator inspection and a new
Commander session.

Ctrl-C remains intentionally fast: both active controller goals are cancelled
before task cancellation unwinds, and no return or IDLE motion is started. This
can leave the current object and a prefetched next object attached; physically
restore them before the next run.

By contrast, natural completion of a finite task occludes the glass, locks both
arms, returns staged objects, and stops without an extra IDLE move.

## Teensy and service resilience

The micro-ROS firmware no longer uses a very short clock-sync call as its
connection-liveness test. It pings the agent with a realistic timeout, performs
clock synchronization separately as best-effort maintenance, tears down a lost
session best-effort, and returns to the reconnect state instead of becoming
permanently unrecoverable because one cleanup call failed.

Commander retries one timed-out call for idempotent Teensy setters: arm lock,
smartglass state, and solenoid state. Repeating these setters is safe and lets a
request survive the narrow interval in which the micro-ROS session reconnects.

Laser diagnostic logs include raw state transitions, debounced last-break
timestamp changes, sensor delay, and arm-lock state. The diagnostics do not
weaken or bypass the safety gate.

## Development-environment changes

The build wrapper safely parses the selected uv extra and defaults to CPU
PyTorch if the environment has not yet been generated. The current environment
workflow uses the explicit `COMMANDER_RUNTIME` setting from `main`: `runc`
selects CPU dependencies and `nvidia` selects the configured CUDA extra.

## Configuration summary

| Setting | Current value | Purpose |
| --- | ---: | --- |
| `planning.default_max_attempts` | 5 | Normal planning retries |
| `planning.fetched_max_attempts` | 5 | Difficult attached-object FETCHED planning |
| `fetch_recovery.enable` | `true` | Enable one conditional stage recovery |
| `fetch_recovery.max_attempts` | 5 | Planning attempts for the recovery waypoint |
| `fetch_recovery.pre_fetch_transit_goal` | `idle` | Safe transit before retrying PRE_FETCH |
| `startup_pre_fetch_scaling.velocity_scaling_factor` | `1.0` | Velocity scaling for only the first PRE_FETCH after Commander starts |
| `startup_pre_fetch_scaling.acceleration_scaling_factor` | `0.3` | Gentler acceleration for only the first PRE_FETCH after Commander starts |
| `fetch_recovery.fetched_clearance_offset` | `[0.22, 0.0, -0.18]` | Attached-object clearance before retrying FETCHED |
| `skip_idle_on_return` | `true` | Remove the unnecessary final IDLE motion |
| `interruptions.max_attempts` | 3 | Motion attempts after an interruption |
| `interruptions.max_controller_recovery_attempts` | 5 | UR restoration cycles for one laser interruption |
| `safe_to_execute.required_time` | 0.5 s | Required continuous clear/safe period |
| joint `max_acceleration` | 14.0 rad/s^2 | Global acceleration ceiling with normal joint velocity limits |
| joint `max_jerk` | 500.0 rad/s^3 | Restored value from the 16 rad/s^2 configuration; inactive unless smoothing is requested |
| request `apply_smoothing` | `false` | Restore the 16 rad/s^2 configuration's TOTG-only post-processing |
| `right_manipulation_interface.pre_fetch_from_idle_overrides.small_object_26.acceleration_scaling_factor` | `0.857142857` | Effective 12 rad/s^2 only for right `small_object_26` IDLE → PRE_FETCH |
| `right_manipulation_interface.present_overrides.big_object_6.velocity_scaling_factor` | `0.75` | Approximately 2.35 rad/s maximum only for right `big_object_6` FETCHED/RESETTED → PRESENTED; cached paths are retimed with this limit before execution |
| `right_manipulation_interface.unpresent_overrides.big_object_6.velocity_scaling_factor` | `0.75` | The same narrow cap only for right `big_object_6` PRESENTED → NEEDS_RESET, preventing the reverse path from reaching the base-joint ceiling |

## Validation evidence

The implementation is covered by deterministic tests for preflight
fingerprints and branch loading, planning serialization, trajectory validation,
fetch-stage recovery, immediate trial retry, cleanup behavior, fatal UR faults,
laser edge tracking, presentation entry/exit interruption, retained region
leases, re-breaks during controller reset, pre-retry safety gates, and bounded
restoration. A deterministic stress test also performs 100 consecutive
presentation-region interruptions and recoveries.

Two extended checks were completed on 2026-08-19:

- **Simulation:** 500 trials over approximately 1 hour 18 minutes using all 25
  accessible objects; 500 presentations, no object misses, two recovered laser
  interruptions, and no fatal fault.
- **Real rig:** 1,179 presented trials over approximately 3 hours 2 minutes
  using the 25-object preflight set; no retrieval or presentation misses. All
  12 laser-interrupted motions recovered, including 10 cases where restoration
  correctly restarted after another beam break. Three `big_object_5` fetch
  stages used the bounded recovery and succeeded. The run ended cleanly by
  operator Ctrl-C with no fatal rig fault or software crash.

These results exercise the recovery paths but do not replace preflight or the
operator's physical rig inspection after mounts, calibration, or attached
objects change.
