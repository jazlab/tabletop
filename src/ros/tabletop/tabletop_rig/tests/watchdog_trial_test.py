"""Exercise the actual Commander trial coordinator with fake goals and URs."""

import asyncio
import threading
from functools import wraps
from types import SimpleNamespace as NS

import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from tabletop_rig.exceptions import (
    ExecutionPreventedError,
    ExecutionStoppedError,
    PlanningError,
    RigSafetyError,
)
from tabletop_rig.interfaces.moveit.object_manipulation import (
    ManipulationState,
    ObjectManipulationInterface,
    contained_storage_motion,
)
from tabletop_rig.interfaces.moveit.requests import (
    JointStateDeltaDict,
    PlanRequest,
)
from tabletop_rig.nodes import commander as module
from tabletop_rig.safety_stream import SafetyStreamDeadline
from tabletop_rig.watchdog_trial import (
    FIXED_TARGET_MOVE,
    StandstillEvidence,
    WatchdogTrial,
    watchdog_replan_start,
)


def run(coro):
    @wraps(coro)
    def wrapper(*args, **kwargs):
        return asyncio.run(coro(*args, **kwargs))

    return wrapper


def test_trial_deadline_persists_between_holds_without_relaxing_handoff():
    clock = NS(now=0.0)
    deadline = SafetyStreamDeadline(0.1, clock=lambda: clock.now)
    deadline.received()
    deadline.arm()
    deadline.use_trial_deadline(0.3)
    clock.now = 0.299
    assert deadline.dispatch_status() == (None, True)
    clock.now = 0.3
    assert deadline.failure() is not None
    clock.now = 1.4
    deadline.received()
    assert not deadline.dispatch_status()[1]
    clock.now = 1.55
    with pytest.raises(RuntimeError, match="Sensor stale"):
        deadline.finish_trial_hold()
    deadline.received()
    deadline.finish_trial_hold()
    assert deadline.dispatch_status() == (None, True)
    for _ in range(2):
        clock.now += 0.151
        assert not deadline.fresh()
        assert deadline.dispatch_status() == (None, True)
        clock.now += 0.150
        assert "limit 0.300s" in deadline.failure()
        deadline.received()
        deadline.finish_trial_hold()
        assert deadline.dispatch_status() == (None, True)


def test_independent_monitor_watches_again_after_trial_rearm():
    deadline = SafetyStreamDeadline(0.15)
    deadline.received()
    deadline.arm()
    deadline.use_trial_deadline(0.3)
    first, second = threading.Event(), threading.Event()
    failures = []

    def handle(failure):
        failures.append(failure)
        (first if len(failures) == 1 else second).set()
        return None if len(failures) == 1 else object()

    node = NS(_sensor_deadline=deadline, _handle_sensor_gap=handle)
    monitor = threading.Thread(
        target=module.Commander._watch_sensor_stream, args=(node,)
    )
    monitor.start()
    try:
        assert first.wait(2)
        assert not second.wait(0.05)  # No busy loop on the same latch.
        deadline.received()
        deadline.finish_trial_hold()
        assert not second.wait(
            0.16
        )  # The stricter normal limit did not return.
        assert second.wait(2)  # No packet callback was needed to detect it.
        assert len(failures) == 2
        assert failures[0] is not failures[1]
        assert all("limit 0.300s" in failure for failure in failures)
    finally:
        deadline.disarm()
        monitor.join(2)
    assert not monitor.is_alive()


def test_normal_watchdog_cannot_be_rearmed_as_a_trial():
    clock = NS(now=0.0)
    deadline = SafetyStreamDeadline(0.1, clock=lambda: clock.now)
    deadline.received()
    deadline.arm()
    clock.now = 0.101
    deadline.received()
    with pytest.raises(RuntimeError, match="No armed watchdog trial"):
        deadline.finish_trial_hold()
    assert "limit 0.100s" in deadline.failure()
    assert not deadline.dispatch_status()[1]


def samples(evidence, t, *, clear=True, right=True, source=None):
    for arm in ("left", "right") if right else ("left",):
        evidence.joint(arm, t, t, t, (0.0,) * 6, (0.0,) * 6)
    evidence.reading(t if source is None else source, t, t, clear)


@pytest.mark.parametrize(
    "event", ["break", "gap", "frozen", "prestop", "moving"]
)
def test_clear_evidence_rejects_disturbed_readings(event):
    evidence = StandstillEvidence()
    for i in range(13):
        samples(evidence, i / 100)
    assert evidence.begin_clear(0.12, 0.12)
    for i in range(13, 123):
        t = i / 100
        if event == "gap" and 46 < i < 64:
            continue
        if event == "moving" and i == 60:
            evidence.joint("right", t, t, t, (0.0,) * 6, (0.5,) * 6)
            continue
        samples(
            evidence,
            t,
            clear=not (event == "break" and i == 60),
            source=0.20
            if event == "frozen" and i == 60
            else 0.11
            if event == "prestop" and i == 60
            else None,
        )
    assert not evidence.ready(1.22, 1.22)
    for i in range(123, 195):
        samples(evidence, i / 100)
    assert evidence.ready(1.94, 1.94)
    assert not evidence.ready(2.05, 2.05)


class FakeArm:
    def __init__(self, name, events, active):
        self.name, self.events = name, events
        self.group_name = f"{name}_manipulator"
        self.presentation_safety_required = active
        self.active = active
        self.goal = NS(status=GoalStatus.STATUS_EXECUTING) if active else None
        self.confirm = False
        self.on_play = lambda: None
        self._ur = self._manipulator = self

    def watchdog_goal_snapshot(self):
        return self.active, self.goal

    def stop_execution(self):
        self.events.append(("cancel", self.name))

    def stop_program(self, *, force):
        assert force
        self.events.append(("stop", self.name))

    async def watchdog_confirm_stopped(self):
        return self.confirm

    async def watchdog_play(self, guard):
        with guard():
            self.events.append(("play", self.name))
        self.on_play()

    async def is_ready(self):
        return True


def commander_fixture(monkeypatch):
    node = object.__new__(module.Commander)
    node._robot_dispatch_lock = threading.Lock()
    node._rig_safety_fault_lock = threading.Lock()
    node._execution_shutdown_requested = threading.Event()
    node._rig_safety_fault = None
    node._rig_safety_monitor_armed = True
    node._rig_safety_loop = asyncio.get_running_loop()
    node._rig_safety_event = asyncio.Event()
    node._watchdog_trial = WatchdogTrial()
    node._active_trial_details = {}
    node.publish_task_detail = lambda *args, **kwargs: None

    async def existing_reference_sync():
        pass

    node._ensure_watchdog_sync = existing_reference_sync
    node._teensy = NS(safe_to_execute=True)
    events = []
    clock = NS(t=0.0)
    monkeypatch.setattr(module, "time", NS(monotonic=lambda: clock.t))
    node.get_clock = lambda: NS(
        now=lambda: NS(nanoseconds=round(clock.t * 1e9))
    )
    node.log = lambda *args, **kwargs: None
    node.param = lambda k: False
    node._sensor_deadline = NS(
        failure=lambda: "timed out",
        finish_trial_hold=lambda: events.append(("rearm", "")),
    )
    node._validate_watchdog_plan_state = lambda measured: None
    left, right = (
        FakeArm("left", events, True),
        FakeArm("right", events, False),
    )
    node._manipulation_contexts = {"left": left, "right": right}
    node._watchdog_trial.steps = {left: "present_object"}
    return node, clock, events, left, right


@run
async def test_watchdog_missing_reference_pulse_must_be_observed(monkeypatch):
    node, clock, _, _, _ = commander_fixture(monkeypatch)
    clock.t = 10.0
    node._watchdog_trial.held = True
    node._last_sync_on_ns = 0
    details = []
    node.publish_task_detail = lambda kind, **fields: details.append(kind)
    calls = []

    async def set_pulses(*, enable):
        calls.append(enable)

    node.set_sync_pulses = set_pulses
    pending = asyncio.create_task(module.Commander._ensure_watchdog_sync(node))
    await asyncio.sleep(0.04)
    assert calls == [True]
    assert (
        not pending.done()
    )  # Service acknowledgment is not a physical pulse.
    node._last_sync_on_ns = 10_100_000_000
    await asyncio.wait_for(pending, timeout=1)
    assert details == ["watchdog_sync_gap", "watchdog_sync_restored"]
    clock.t = 10.2
    await module.Commander._ensure_watchdog_sync(node)
    assert calls == [True]  # Never restart an already advancing pulse train.


@pytest.mark.parametrize(
    "case", ["success", "rebreak_between_plays", "operator_stop"]
)
@pytest.mark.parametrize(
    "right_step, in_presentation",
    [
        ("unpresent_object", True),
        (FIXED_TARGET_MOVE, True),
        (FIXED_TARGET_MOVE, False),
    ],
)
@run
async def test_actual_hold_and_replay_guard(
    monkeypatch, case, right_step, in_presentation
):
    node, clock, events, left, right = commander_fixture(monkeypatch)
    right.active = True
    right.presentation_safety_required = in_presentation
    right.goal = NS(status=GoalStatus.STATUS_EXECUTING)
    node._watchdog_trial.steps[right] = right_step
    assert node._handle_sensor_gap("timed out") is None
    assert events == [
        ("cancel", "left"),
        ("stop", "left"),
        ("cancel", "right"),
        ("stop", "right"),
    ]
    with pytest.raises(ExecutionPreventedError):
        with node.guard_robot_dispatch():
            pytest.fail("ordinary robot goal accepted while held")
    evidence = node._watchdog_trial.evidence
    left.goal.status = GoalStatus.STATUS_CANCELED
    right.goal.status = GoalStatus.STATUS_CANCELED
    left.confirm = True
    for i in range(20):
        clock.t = i / 100
        samples(evidence, clock.t)
    await asyncio.sleep(0.07)
    assert evidence.begin is None  # Right dashboard has not confirmed.
    right.confirm = True
    await asyncio.sleep(0.07)
    assert evidence.begin is not None
    for i in range(20, 119):
        clock.t = i / 100
        samples(evidence, clock.t)
    assert not evidence.ready(clock.t, clock.t)
    if case == "rebreak_between_plays":
        left.on_play = lambda: node._teensy.__setattr__(
            "safe_to_execute", False
        )
    if case == "operator_stop":
        node._execution_shutdown_requested.set()
    for i in range(119, 123):
        clock.t = i / 100
        samples(evidence, clock.t)
    await asyncio.wait_for(node._watchdog_trial.job, 2)
    if case == "success":
        assert events[-3:] == [
            ("play", "left"),
            ("play", "right"),
            ("rearm", ""),
        ]
        assert not node._watchdog_trial.held
    elif case == "rebreak_between_plays":
        assert ("play", "left") in events
        assert ("play", "right") not in events
        assert node._rig_safety_fault is None
        assert node._watchdog_trial.held
        assert node._watchdog_trial.restart_blocked
    else:
        assert not any(event[0] == "play" for event in events)


@pytest.mark.parametrize(
    "failure",
    [
        "unknown_goal",
        "unapproved_step",
        "unapproved_after_recovery",
        "reset_contact",
        "approach_in_presentation",
    ],
)
@run
async def test_unsupported_pause_stops_both_without_replay(
    monkeypatch, failure
):
    node, _, events, left, right = commander_fixture(monkeypatch)
    if failure == "unknown_goal":
        left.goal = None
    else:
        right.active = right.presentation_safety_required = True
        right.goal = NS(status=GoalStatus.STATUS_EXECUTING)
        node._watchdog_trial.steps[right] = "move"
        if failure == "reset_contact":
            right.presentation_safety_required = False
            node._watchdog_trial.steps[right] = "reset_manipulation"
        if failure == "approach_in_presentation":
            node._watchdog_trial.steps[right] = "_reset_approach"
        if failure == "unapproved_after_recovery":
            node._watchdog_trial.evidence = StandstillEvidence()
            node._watchdog_trial.measured_start = {
                "left_shoulder_pan_joint": 0.5
            }
    assert node._handle_sensor_gap("timed out") is None
    assert events == [
        ("cancel", "left"),
        ("stop", "left"),
        ("cancel", "right"),
        ("stop", "right"),
    ]
    await asyncio.sleep(0)
    assert node._watchdog_trial.job is None
    assert node._watchdog_trial.held
    assert node._watchdog_trial.restart_blocked
    assert node._rig_safety_fault is None
    assert not node._rig_safety_event.is_set()
    # All dispatch stays blocked, even a storage operation that was
    # previously allowed to finish during a recoverable hold.
    right.presentation_safety_required = False
    node._watchdog_trial.storage_groups.add(right.group_name)
    with pytest.raises(ExecutionPreventedError):
        with node.guard_robot_dispatch(trajectory_group=right.group_name):
            pytest.fail("trajectory admitted during an operator hold")
    waiter = asyncio.create_task(node.wait_watchdog_hold())
    await asyncio.sleep(0)
    assert not waiter.done()
    node.request_execution_shutdown()
    with pytest.raises(asyncio.CancelledError):
        await asyncio.wait_for(waiter, 0.5)


@run
async def test_stale_notification_cannot_take_over_new_outage(monkeypatch):
    node, _, events, _, _ = commander_fixture(monkeypatch)
    old = "timed out"
    current = old.encode().decode()
    assert old == current and old is not current
    node._sensor_deadline.failure = lambda: current
    assert node._handle_sensor_gap(old) is None
    assert not node._watchdog_trial.held
    assert not events
    assert node._handle_sensor_gap(current) is None
    assert node._watchdog_trial.held
    await asyncio.sleep(0)  # Let the scheduled recovery task be created.
    if node._watchdog_trial.job is None:
        await asyncio.sleep(0)
    job = node._watchdog_trial.job
    assert job is not None
    job.cancel()
    await asyncio.gather(job, return_exceptions=True)


@run
async def test_second_hold_requires_new_standstill_and_clear_evidence(
    monkeypatch,
):
    node, clock, events, left, right = commander_fixture(monkeypatch)
    trial = node._watchdog_trial
    previous = None
    for turn in range(2):
        start = 1200.0 * turn
        clock.t = start
        left.goal.status = GoalStatus.STATUS_EXECUTING
        left.confirm = False
        before = len(events)
        assert node._handle_sensor_gap("timed out") is None
        evidence = trial.evidence
        assert evidence is not previous
        assert trial.measured_start is None
        assert trial.held
        left.goal.status = GoalStatus.STATUS_CANCELED
        for i in range(20):
            clock.t = start + i / 100
            samples(evidence, clock.t)
        await asyncio.sleep(0.07)
        assert evidence.begin is None
        assert not any(event[0] == "play" for event in events[before:])
        left.confirm = True
        await asyncio.sleep(0.07)
        assert evidence.begin is not None
        for i in range(20, 110):
            clock.t = start + i / 100
            samples(evidence, clock.t)
        assert not evidence.ready(clock.t, clock.t)
        for i in range(110, 125):
            clock.t = start + i / 100
            samples(evidence, clock.t)
        await asyncio.wait_for(trial.job, 2)
        assert not trial.held
        assert events[before:] == [
            ("cancel", "left"),
            ("stop", "left"),
            ("play", "left"),
            ("rearm", ""),
        ]
        previous = evidence


@pytest.mark.parametrize("stops", [1, 2])
@pytest.mark.parametrize("step", ["present_object", "reset_object"])
@run
async def test_interrupted_step_retries_same_object_with_measured_start(
    monkeypatch,
    stops,
    step,
):
    node, _, _, ctx, _ = commander_fixture(monkeypatch)
    trial = node._watchdog_trial
    trial.steps.clear()  # No outer operation for this direct call.
    calls = []
    starts = [{"left_shoulder_pan_joint": value} for value in (0.5, 0.7)]

    async def attempt(self, object_id, *, fresh_plan=False):
        assert trial.steps[self] == step
        calls.append((object_id, fresh_plan, watchdog_replan_start.get()))
        if len(calls) <= stops:
            # The coordinator finished a new hold while canceling this goal.
            trial.evidence = StandstillEvidence()
            trial.measured_start = starts[len(calls) - 1]
            raise ExecutionStoppedError(
                "cancelled", group_name="left_manipulator"
            )
        return "arrived"

    attempt.__name__ = step
    execute = module.handle_interruptions(attempt)
    node._sensor_deadline.failure = lambda: None

    async def nothing():
        return None

    ctx._node = ctx.node = node
    ctx.param = lambda key: 1
    ctx._raise_if_rig_safety_faulted = lambda: None
    ctx._recover_after_laser_stop = nothing
    ctx._safe_to_execute_condition = lambda: True
    ctx._laser_break_generation_value = lambda: 0
    ctx.log = lambda *args, **kwargs: None
    assert await execute(ctx, "same-object") == "arrived"
    assert calls == [("same-object", False, None)] + [
        ("same-object", True, start) for start in starts[:stops]
    ]
    assert not trial.steps
    assert watchdog_replan_start.get() is None


@pytest.mark.parametrize(
    "options",
    [
        {"goal": JointStateDeltaDict({"wrist": 0.1})},
        {"goal": []},
        {"goals": ["idle", "fetched"]},
        {"goal": "fetched", "planning_pipeline": "linear"},
        {"request": PlanRequest(goal="fetched", pose_link="some_other_link")},
        {"goal": "fetched", "planning_pipeline": "unknown"},
    ],
)
def test_unclassified_motion_is_not_a_fixed_target(options):
    assert (
        module._fixed_target_watchdog_request(
            (),
            options,
            planning_frame="world",
            pose_link="tool",
        )
        is None
    )


def test_tool_relative_pose_is_not_a_fixed_target():
    goal = PoseStamped()
    goal.header.frame_id = "tcp"
    assert (
        module._fixed_target_watchdog_request(
            (),
            {"goal": goal},
            planning_frame="world",
            pose_link="tool",
        )
        is None
    )


@pytest.mark.parametrize("attachment_changed", [False, True])
@run
async def test_final_positioning_preserves_goal_and_never_uses_cache_on_retry(
    monkeypatch,
    attachment_changed,
):
    node, _, _, _, _ = commander_fixture(monkeypatch)
    node._sensor_deadline.failure = lambda: None
    trial = node._watchdog_trial
    trial.steps.clear()
    ctx = object.__new__(module.ManipulationContextManager)
    ctx._node = node
    ctx._entered_context, ctx._exited_context = True, False
    ctx._force_presentation_safety = False
    ctx._rig_safety_fault_getter = lambda: None
    ctx._safe_to_execute_condition = lambda: True
    ctx._laser_break_generation_value = lambda: 0
    ctx.param = lambda _: 1
    ctx.log = lambda *args, **kwargs: None
    checked = []
    goal = PoseStamped()
    goal.header.frame_id = "world"
    goal.pose.position.x = 0.95
    goal.pose.orientation.w = 1.0
    call_log = []
    measured = {"right_shoulder_pan_joint": 0.5}
    held = NS(object_id="big_object_6")

    async def recover():
        pass

    async def block(reason):
        assert "checkpoint changed" in reason
        raise asyncio.CancelledError()

    async def move(request=None, *, cache_trajectories=True, **options):
        assert trial.steps[ctx] == FIXED_TARGET_MOVE
        assert (request is None) == (not call_log)
        if request is None:
            request = PlanRequest(**options)
        call_log.append(
            (
                request.goal.pose.position.x,
                request.use_cache,
                cache_trajectories,
                watchdog_replan_start.get(),
            )
        )
        assert request.velocity_scaling_factor == 0.7
        if len(call_log) == 1:
            # The source goal can change while the original move is interrupted.
            goal.pose.position.x = 1.1
            trial.evidence = StandstillEvidence()
            trial.measured_start = measured
            if attachment_changed:
                held.object_id = None
            raise ExecutionStoppedError(
                "cancelled", group_name="right_manipulator"
            )

    ctx._recover_after_laser_stop = recover
    node._wait_watchdog_operator_stop = block
    ctx._manipulator = NS(
        current_manipulation_id="big_object_6",
        manipulation_state=ManipulationState.PRESENTED,
        presentation_region_active=True,
        _moveit=NS(planning_frame="world"),
        default_pose_link="tool",
        _get_attached_object_id=lambda: held.object_id,
        _validate_manipulation_state=lambda: checked.append(True),
        plan_and_move=move,
    )
    if attachment_changed:
        with pytest.raises(asyncio.CancelledError):
            await ctx.plan_and_move(goal=goal, velocity_scaling_factor=0.7)
        assert call_log == [(0.95, True, True, None)]
        assert not checked
    else:
        await ctx.plan_and_move(goal=goal, velocity_scaling_factor=0.7)
        assert call_log == [
            (0.95, True, True, None),
            (0.95, False, False, measured),
        ]
        assert checked == [True]
    assert watchdog_replan_start.get() is None
    assert not trial.steps


@run
async def test_reset_outside_presentation_stops_and_can_rearm(monkeypatch):
    node, clock, events, left, _ = commander_fixture(monkeypatch)
    trial = node._watchdog_trial
    left.presentation_safety_required = False
    trial.steps[left] = "reset_object"
    assert node._handle_sensor_gap("timed out") is None
    assert not trial.restart_blocked
    assert events == [("cancel", "left"), ("stop", "left")]
    left.goal.status = GoalStatus.STATUS_CANCELED
    left.confirm = True
    for i in range(20):
        clock.t = i / 100
        samples(trial.evidence, clock.t)
    await asyncio.sleep(0.07)
    assert trial.evidence.begin is not None
    for i in range(20, 125):
        clock.t = i / 100
        samples(trial.evidence, clock.t)
    await asyncio.wait_for(trial.job, 2)
    assert events[-2:] == [("play", "left"), ("rearm", "")]
    assert not trial.held


@run
async def test_recovery_timeout_parks_without_ending_session(monkeypatch):
    node, _, events, _, _ = commander_fixture(monkeypatch)
    monkeypatch.setattr(module, "MAX_HOLD", 0.03)
    details = []
    node.publish_task_detail = lambda kind, **fields: details.append(kind)
    assert node._handle_sensor_gap("timed out") is None
    await asyncio.sleep(0)
    await asyncio.wait_for(node._watchdog_trial.job, 1)
    assert node._watchdog_trial.held
    assert "TimeoutError" in node._watchdog_trial.restart_blocked
    assert node._rig_safety_fault is None
    assert not node._rig_safety_event.is_set()
    assert not any(event[0] in {"play", "rearm"} for event in events)
    assert details == ["watchdog_hold", "watchdog_restart_blocked"]


@run
async def test_watchdog_pregate_defers_dashboard_recovery(monkeypatch):
    node, _, _, ctx, _ = commander_fixture(monkeypatch)
    trial = node._watchdog_trial
    calls = []
    node._sensor_deadline.failure = lambda: None
    ctx._node = ctx.node = node
    ctx.param = lambda key: 1
    ctx._raise_if_rig_safety_faulted = lambda: None
    ctx._safe_to_execute_condition = lambda: True
    ctx._laser_break_generation_value = lambda: 0

    async def recover():
        calls.append("recover")
        if len(calls) == 1:
            trial.held = True
            raise module.WatchdogDispatchHeldError("hold", group_name="both")

    ctx._recover_after_laser_stop = recover

    @module.handle_interruptions
    async def reset_object(self):
        calls.append("step")

    attempt = asyncio.create_task(reset_object(ctx))
    try:
        await asyncio.sleep(0)
        assert calls == ["recover"]
        assert not attempt.done()
        trial.held = False
        await asyncio.wait_for(attempt, 0.5)
        assert calls == ["recover", "recover", "step"]
    finally:
        if not attempt.done():
            attempt.cancel()
            await asyncio.gather(attempt, return_exceptions=True)


@pytest.mark.parametrize("allow_contact", [False, True])
@run
async def test_mid_reset_replans_to_saved_start_before_full_reset(
    allow_contact,
):
    checkpoint = object()
    measured = {"left_shoulder_pan_joint": 0.5}
    calls = []

    async def plan_and_execute(request=None, **kwargs):
        calls.append((request, kwargs, watchdog_replan_start.get()))

    reset_request = NS(use_cache=True, waypoints=["first", "second", "last"])
    manipulator = NS(
        _manipulation_state=ManipulationState.PRE_RESET,
        _last_pre_reset_state=checkpoint,
        _validate_target_object=lambda *args, **kwargs: None,
        _get_reset_config=lambda _: NS(
            object_allowed_collision_ids=["fixture"]
            if allow_contact
            else None,
            additional_allowed_collisions=None,
            reset_request=reset_request,
        ),
        _moveit=NS(
            allow_collision=lambda *args: [("object", "fixture")],
            disallow_collision=lambda *args: calls.append(
                "restore collisions"
            ),
        ),
        log=lambda *args, **kwargs: None,
        plan_and_execute=plan_and_execute,
    )
    token = watchdog_replan_start.set(measured)
    try:
        await ObjectManipulationInterface._reset_object_impl(
            manipulator, "object", fresh_plan=True
        )
        assert watchdog_replan_start.get() is measured
    finally:
        watchdog_replan_start.reset(token)
    assert calls[0] == (
        None,
        {
            "goal": checkpoint,
            "use_cache": False,
            "cache_trajectories": False,
            **({"planning_pipeline": "linear"} if allow_contact else {}),
        },
        measured,
    )
    request, kwargs, start = calls[1]
    assert request.waypoints == reset_request.waypoints
    assert not request.use_cache and reset_request.use_cache
    assert kwargs == {"cache_trajectories": False}
    assert start is None
    assert calls[2:] == (["restore collisions"] if allow_contact else [])
    assert manipulator._manipulation_state is ManipulationState.RESETTED


@pytest.mark.parametrize(
    ("interrupt_fixture", "outcome"),
    [
        (False, "success"),
        (False, "attachment_changed"),
        (False, "no_path"),
        (True, "success"),
        (True, "attachment_changed"),
    ],
)
@run
async def test_cleanup_reset_recovers_without_replaying_cleanup(
    monkeypatch,
    interrupt_fixture,
    outcome,
):
    node, clock, events, left, right = commander_fixture(monkeypatch)
    trial = node._watchdog_trial
    left.active = False
    left.goal = None
    trial.steps.clear()
    stream = NS(failure=None)
    node._sensor_deadline.failure = lambda: stream.failure

    def rearm():
        stream.failure = None
        events.append(("rearm", ""))

    node._sensor_deadline.finish_trial_hold = rearm
    ctx = object.__new__(module.ManipulationContextManager)
    ctx._node = node
    ctx._entered_context, ctx._exited_context = True, False
    ctx._force_presentation_safety = False
    ctx._execution_shutdown_requested = node._execution_shutdown_requested
    ctx._rig_safety_fault_getter = lambda: None
    ctx._laser_break_generation_value = lambda: 0
    ctx.param = lambda key: 1
    ctx.log = lambda *args, **kwargs: None
    ctx._ur = right
    ctx._teensy = node._teensy

    async def no_laser_stop():
        pass

    ctx._recover_after_laser_stop = no_laser_stop
    reset_request = NS(use_cache=True)
    held_object = "big_object_5"
    approach_active = asyncio.Event()
    cancel_acknowledged = asyncio.Event()
    checkpoint = object()
    plans = []

    async def plan_and_execute(
        request=None, *, goal=None, cache_trajectories=False, **kwargs
    ):
        plans.append((goal, kwargs, watchdog_replan_start.get()))
        if len(plans) == (2 if interrupt_fixture else 1):
            assert trial.steps[ctx] == (
                "_reset_during_cleanup"
                if interrupt_fixture
                else "_reset_approach"
            )
            right.active = True
            right.goal = NS(status=GoalStatus.STATUS_EXECUTING)
            approach_active.set()
            await cancel_acknowledged.wait()
            raise ExecutionStoppedError(
                "cancelled", group_name=right.group_name
            )
        if goal == "reset-start":
            assert trial.steps[ctx] == "_reset_approach"
            if outcome == "no_path":
                raise PlanningError(
                    "no valid path", group_name=right.group_name
                )
        else:
            assert trial.steps[ctx] == "_reset_during_cleanup"
            assert m._manipulation_state is ManipulationState.PRE_RESET
            assert m._last_pre_reset_state is checkpoint
            if goal is None:
                assert request is not reset_request and not request.use_cache

    async def return_object(object_id, **kwargs):
        assert trial.steps[ctx] == "reset_manipulation"
        assert m._manipulation_state is ManipulationState.RESETTED
        assert object_id == held_object
        events.append(("return", object_id))

    m = NS(
        _current_manipulation_id=held_object,
        current_manipulation_id=held_object,
        manipulation_state=ManipulationState.PRE_RESET,
        _manipulation_state=ManipulationState.NEEDS_RESET,
        _last_pre_reset_state=None,
        _presentation_region_acquired=False,
        presentation_region_active=False,
        group_name=right.group_name,
        _manipulation_lock=asyncio.Lock(),
        _validate_manipulation_state=lambda: None,
        _validate_target_object=lambda *args, **kwargs: None,
        _get_attached_object_id=lambda: (
            None if outcome == "attachment_changed" else held_object
        ),
        _get_reset_config=lambda _: NS(
            start_goal="reset-start",
            reset_request=reset_request,
            object_allowed_collision_ids=None,
            additional_allowed_collisions=None,
        ),
        _moveit=NS(get_current_state=lambda: checkpoint),
        _return_object_impl=return_object,
        plan_and_execute=plan_and_execute,
        watchdog_goal_snapshot=right.watchdog_goal_snapshot,
        stop_execution=right.stop_execution,
        log=ctx.log,
    )
    for method in (
        "reset_manipulation",
        "_reset_manipulation_impl",
        "_reset_object_impl",
        "_plan_reset_approach",
    ):
        setattr(
            m, method, getattr(ObjectManipulationInterface, method).__get__(m)
        )
    ctx._manipulator = m
    node._manipulation_contexts["right"] = ctx
    pending = asyncio.create_task(ctx.reset_manipulation())
    try:
        await asyncio.wait_for(approach_active.wait(), 1)
        stream.failure = "timed out"
        assert node._handle_sensor_gap(stream.failure) is None
        assert trial.held and trial.restart_blocked is None
        assert events == [("cancel", "right"), ("stop", "right")]
        right.goal.status = GoalStatus.STATUS_CANCELED
        right.active, right.confirm = False, True
        cancel_acknowledged.set()
        for i in range(20):
            clock.t = i / 100
            samples(trial.evidence, clock.t)
        await asyncio.sleep(0.07)
        assert trial.evidence.begin is not None
        for i in range(20, 110):
            clock.t = i / 100
            samples(trial.evidence, clock.t)
        assert not trial.evidence.ready(clock.t, clock.t)
        initial_plans = [("reset-start", {}, None)]
        if interrupt_fixture:
            initial_plans.append((None, {}, None))
        assert plans == initial_plans
        for i in range(110, 125):
            clock.t = i / 100
            samples(trial.evidence, clock.t)
        await asyncio.wait_for(trial.job, 1)
        if outcome == "success":
            await asyncio.wait_for(pending, 1)
            assert plans == initial_plans + [
                (
                    checkpoint if interrupt_fixture else "reset-start",
                    {"use_cache": False},
                    trial.measured_start,
                ),
                (None, {}, None),
            ]
            assert events[-3:] == [
                ("play", "right"),
                ("rearm", ""),
                ("return", held_object),
            ]
            assert not trial.steps
        else:
            for _ in range(30):
                if trial.restart_blocked:
                    break
                await asyncio.sleep(0.02)
            assert trial.held and trial.restart_blocked
            assert (
                "checkpoint"
                if outcome == "attachment_changed"
                else "no valid path"
            ) in trial.restart_blocked
            assert len(plans) == len(initial_plans) + (outcome == "no_path")
            assert not any(event[0] == "return" for event in events)
            assert not pending.done()
    finally:
        for task in (pending, trial.job):
            if task is not None:
                if not task.done():
                    task.cancel()
                await asyncio.gather(task, return_exceptions=True)


@pytest.mark.parametrize("presentation_active", [True, False])
@run
async def test_contained_storage_finishes_without_cancellation_or_replay(
    monkeypatch,
    presentation_active,
):
    node, clock, events, left, right = commander_fixture(monkeypatch)
    trial = node._watchdog_trial
    stream = NS(failure=None)
    node._sensor_deadline.failure = lambda: stream.failure
    node._sensor_deadline.dispatch_status = lambda: (
        stream.failure,
        stream.failure is None,
    )

    def rearm():
        stream.failure = None
        events.append(("rearm", ""))

    node._sensor_deadline.finish_trial_hold = rearm
    left.active = left.presentation_safety_required = presentation_active
    if not presentation_active:
        left.goal = None
        trial.steps.clear()
    right.active = True
    right.goal = NS(status=GoalStatus.STATUS_EXECUTING)
    right._watchdog_storage_scope = node.watchdog_storage_motion
    in_storage = asyncio.Event()
    finish_storage = asyncio.Event()
    new_storage = asyncio.Event()

    @contained_storage_motion
    async def return_from_cleanup(self):
        in_storage.set()
        await finish_storage.wait()
        # Real return paths can send another mount-contained trajectory as
        # part of the same operation. No dashboard commands are exempt.
        with node.guard_robot_dispatch(trajectory_group=self.group_name):
            events.append(("storage trajectory", self.name))

    async def try_new_storage():
        async with node.watchdog_storage_motion(left.group_name):
            new_storage.set()

    storage = asyncio.create_task(return_from_cleanup(right))
    pending = None
    try:
        await asyncio.wait_for(in_storage.wait(), 2)
        stream.failure = "timed out"
        # The dispatch gate can be the first observer of the outage; it
        # must latch the hold before putting any new presentation goal on wire.
        with pytest.raises(ExecutionPreventedError):
            with node.guard_robot_dispatch(trajectory_group=left.group_name):
                pytest.fail("new presentation trajectory was admitted")
        assert trial.held
        assert events == (
            [("cancel", "left"), ("stop", "left")]
            if presentation_active
            else []
        )
        if presentation_active:
            left.goal.status = GoalStatus.STATUS_CANCELED
            left.confirm = True
        with pytest.raises(ExecutionPreventedError):
            with node.guard_robot_dispatch():
                pytest.fail("dashboard command was admitted")
        right.presentation_safety_required = True
        with pytest.raises(ExecutionPreventedError):
            with node.guard_robot_dispatch(trajectory_group=right.group_name):
                pytest.fail("storage exemption ignored the presentation scope")
        right.presentation_safety_required = False
        pending = asyncio.create_task(try_new_storage())
        evidence = trial.evidence
        for i in range(15):
            clock.t = i / 100
            samples(evidence, clock.t)
        await asyncio.sleep(0.07)
        assert not new_storage.is_set()
        assert evidence.begin is None  # Contained operation hasn't finished.
        finish_storage.set()
        await asyncio.wait_for(storage, 2)
        right.goal.status = GoalStatus.STATUS_SUCCEEDED
        right.active = False
        await asyncio.sleep(0.07)
        assert evidence.begin is not None
        for i in range(15, 110):
            clock.t = i / 100
            samples(evidence, clock.t)
        assert not evidence.ready(clock.t, clock.t)
        for i in range(110, 120):
            clock.t = i / 100
            samples(evidence, clock.t)
        await asyncio.wait_for(trial.job, 2)
        await asyncio.wait_for(pending, 2)
        assert events == (
            [("cancel", "left"), ("stop", "left")]
            if presentation_active
            else []
        ) + [("storage trajectory", "right")] + (
            [("play", "left")] if presentation_active else []
        ) + [("rearm", "")]
        assert not trial.held
        assert not trial.storage_groups
    finally:
        for task in (storage, pending, trial.job):
            if task is not None:
                if not task.done():
                    task.cancel()
                await asyncio.gather(task, return_exceptions=True)


@run
async def test_operator_stop_cancels_even_the_contained_arm(monkeypatch):
    node, _, events, left, right = commander_fixture(monkeypatch)
    right.active = True
    right.goal = NS(status=GoalStatus.STATUS_EXECUTING)
    trial = node._watchdog_trial
    trial.storage_groups.add(right.group_name)
    assert node._handle_sensor_gap("timed out") is None
    assert events == [("cancel", "left"), ("stop", "left")]
    node.request_execution_shutdown()
    with pytest.raises(asyncio.CancelledError):
        with node.guard_robot_dispatch(trajectory_group=right.group_name):
            pytest.fail("storage goal admitted after operator stop")
    assert events[-4:] == [
        ("cancel", "left"),
        ("cancel", "right"),
        ("stop", "left"),
        ("stop", "right"),
    ]
    await asyncio.sleep(0)
    assert trial.job is not None
    await asyncio.wait_for(trial.job, 2)
    assert not any(event[0] == "play" for event in events)


@run
async def test_default_gap_stops_both_arms_even_outside_presentation(
    monkeypatch,
):
    node, _, events, left, right = commander_fixture(monkeypatch)
    node._watchdog_trial = None
    left.presentation_safety_required = right.presentation_safety_required = (
        False
    )
    assert isinstance(node._handle_sensor_gap("timed out"), RigSafetyError)
    assert events == [
        ("cancel", "left"),
        ("stop", "left"),
        ("cancel", "right"),
        ("stop", "right"),
    ]
