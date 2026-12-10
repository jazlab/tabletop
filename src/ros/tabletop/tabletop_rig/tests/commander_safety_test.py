"""Regression tests for Commander rig-wide UR safety handling."""

import asyncio
import threading
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

import pytest
import tabletop_rig.interfaces.moveit.plan_and_execute as plan_module
import tabletop_rig.manipulation_preflight as preflight_module
import tabletop_rig.nodes  # noqa: F401
from geometry_msgs.msg import PoseStamped
from moveit.core.robot_state import RobotState
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.exceptions import ParameterNotDeclaredException
from std_srvs.srv import Trigger
from tabletop_interfaces.msg import TaskEvent, TeensySensor
from tabletop_rig import task_events
from tabletop_rig.exceptions import (
    ExecutionInterruptedError,
    ExecutionPreventedError,
    ExecutionStoppedError,
    ManipulationContextExitedError,
    MaxPlanningAttemptsReachedError,
    NotSafeToExecuteError,
    PlanningError,
    PlanningPipelineError,
    RigExecutionSafetyError,
    RigSafetyError,
    RobotStateCollisionError,
    URSafetyViolationError,
)
from tabletop_rig.interfaces.moveit.moveit import MoveItInterface
from tabletop_rig.interfaces.moveit.object_manipulation import (
    ManipulationState,
    ObjectManipulationInterface,
)
from tabletop_rig.interfaces.moveit.plan_and_execute import (
    PlanAndExecuteInterface,
)
from tabletop_rig.interfaces.moveit.requests import PlanRequest
from tabletop_rig.nodes.commander import (
    Commander,
    ManipulationContextManager,
    _wait_for_task_or_safety_fault,
    handle_interruptions,
)
from tabletop_rig.safety_stream import SafetyStreamDeadline
from tabletop_tasks.tasks.base import BaseObjectInteractionTask
from ur_dashboard_msgs.msg import SafetyMode


def _make_commander(*, simulate: bool) -> Commander:
    commander = object.__new__(Commander)
    commander._rig_safety_fault_lock = threading.Lock()
    commander._robot_dispatch_lock = threading.Lock()
    commander._rig_safety_fault = None
    commander._rig_safety_monitor_armed = True
    commander._entered_context = True
    commander._exited_context = False
    commander._rig_safety_loop = None
    commander._rig_safety_event = None
    commander._sensor_deadline = SafetyStreamDeadline(0.1)
    commander._defer_startup_recovery = False
    commander._sensor_watchdog_thread = None
    commander._operator_stop_lock = threading.Lock()
    commander._operator_stop_future = None
    commander._execution_shutdown_requested = threading.Event()
    commander.log = MagicMock()
    commander.param = MagicMock(return_value=simulate)
    commander._manipulation_contexts = {
        name: SimpleNamespace(
            _manipulator=SimpleNamespace(
                group_name=name, stop_execution=MagicMock()
            ),
            _ur=SimpleNamespace(stop_program=MagicMock()),
        )
        for name in ("left_manipulator", "right_manipulator")
    }
    return commander


def test_operator_stop_uses_ctrl_c_cancellation_path_for_both_arms():
    commander = _make_commander(simulate=False)
    cancel_future = Future()
    commander.bind_operator_stop_future(cancel_future)

    def check_shutdown_intent():
        assert commander._execution_shutdown_requested.is_set()

    for context in commander._manipulation_contexts.values():
        context._manipulator.stop_execution.side_effect = check_shutdown_intent

    response = commander._operator_stop_callback(
        Trigger.Request(), Trigger.Response()
    )

    assert response.success
    assert cancel_future.result() == "operator stop"
    for context in commander._manipulation_contexts.values():
        context._manipulator.stop_execution.assert_called_once_with()
        context._ur.stop_program.assert_not_called()

    repeated = commander._operator_stop_callback(
        Trigger.Request(), Trigger.Response()
    )
    assert repeated.success
    assert "already stopping" in repeated.message


class TestRigSafetyCallback:
    def test_dispatch_inhibited_through_preflight_and_teardown(self):
        commander = _make_commander(simulate=False)
        d = commander._sensor_deadline
        d.received(1, True)
        d.arm(inhibited=True)
        with pytest.raises(RigSafetyError, match="inhibited"):
            with commander.guard_robot_dispatch():
                pytest.fail(
                    "no controller/play/trajectory request in preflight"
                )
        seq = d.receipt_sequence()
        d.received(2, True)
        assert d.promote(seq, 1, 3)
        with commander.guard_robot_dispatch():
            pass
        d.disarm()
        with pytest.raises(RigSafetyError, match="inhibited"):
            with commander.guard_robot_dispatch():
                pytest.fail("no new dispatch during teardown")

    def test_silence_during_motion_latches_without_another_callback(self):
        commander = _make_commander(simulate=False)
        now = [0.0]
        commander._sensor_deadline = SafetyStreamDeadline(
            0.1, clock=lambda: now[0]
        )
        commander._sensor_deadline.received()
        commander._sensor_deadline.arm()
        for context in commander._manipulation_contexts.values():
            context._manipulator.executing = True
            context.presentation_safety_required = False

        # No more ROS messages, task polling, or motion requests.
        watcher = threading.Thread(target=commander._watch_sensor_stream)
        watcher.start()
        now[0] = 0.1
        watcher.join(timeout=2)
        assert not watcher.is_alive()
        with pytest.raises(
            RigSafetyError, match="/teensy/sensor silent"
        ) as fault:
            commander.raise_if_rig_safety_faulted()
        commander._teensy_sensor_callback(TeensySensor())
        assert commander._get_rig_safety_fault() is fault.value
        assert not commander._execution_shutdown_requested.is_set()
        for context in commander._manipulation_contexts.values():
            context._manipulator.stop_execution.assert_called_once_with()
            context._ur.stop_program.assert_called_once_with(force=True)

    def test_receipt_resuming_before_the_watchdog_wakes_cannot_hide_a_gap(
        self,
    ):
        commander = _make_commander(simulate=False)
        now = [0.0]
        commander._sensor_deadline = SafetyStreamDeadline(
            1, clock=lambda: now[0]
        )
        commander._sensor_deadline.received()
        commander._sensor_deadline.arm()
        now[0] = 1.01
        commander._teensy_sensor_callback(TeensySensor())
        assert commander.rig_safety_faulted

    @pytest.mark.parametrize("inhibited", [False, True])
    def test_missing_at_startup_prevents_dashboard_recovery(self, inhibited):
        commander = _make_commander(simulate=False)
        commander._defer_startup_recovery = inhibited
        commander._entered_context = False
        commander._rig_safety_monitor_armed = False
        commander._teensy = AsyncMock()
        commander.destroy_node = MagicMock()
        for context in commander._manipulation_contexts.values():
            context._ur.reset = AsyncMock()
        with pytest.raises(RigSafetyError, match="no /teensy/sensor sample"):
            asyncio.run(commander.__aenter__())
        for context in commander._manipulation_contexts.values():
            context._ur.reset.assert_not_awaited()
            context._ur.stop_program.assert_called_once_with(force=True)
        commander.destroy_node.assert_called_once_with()

    def test_operator_stop_during_preflight_cannot_enable_controllers(self):
        commander = _make_commander(simulate=False)
        commander._defer_startup_recovery = True
        commander._sensor_deadline.received(1, True)
        commander._sensor_deadline.arm(inhibited=True)
        commander.get_clock = MagicMock()
        commander._recover_startup_controllers = AsyncMock()
        commander._execution_shutdown_requested.set()
        with pytest.raises(asyncio.CancelledError):
            asyncio.run(commander.finish_task_preflight())
        assert commander._sensor_deadline.dispatch_status() == (None, False)
        commander._recover_startup_controllers.assert_not_awaited()

    def test_precommand_gate_latches_even_before_watchdog_wakes(self):
        commander = _make_commander(simulate=False)
        now = [0.0]
        commander._sensor_deadline = SafetyStreamDeadline(
            1.0, clock=lambda: now[0]
        )
        commander._sensor_deadline.received()
        commander._sensor_deadline.arm()
        context = _make_laser_context(ready_side_effect=True)
        context._rig_safety_fault_getter = commander._get_rig_safety_fault
        context._raise_if_rig_safety_faulted = (
            commander.raise_if_rig_safety_faulted
        )
        context._manipulator.presentation_region_active = False
        command = AsyncMock()

        @handle_interruptions
        async def motion(self):
            await command()

        now[0] = 2
        with pytest.raises(RigSafetyError, match="/teensy/sensor silent"):
            asyncio.run(motion(context))
        command.assert_not_awaited()
        with pytest.raises(RigSafetyError):
            with commander.guard_robot_dispatch():
                pytest.fail("must not submit a goal or replay a program")

    def test_normal_mode_does_nothing(self):
        commander = _make_commander(simulate=False)
        commander._ur_safety_mode_callback(
            "left_manipulator", SafetyMode(mode=SafetyMode.NORMAL)
        )
        assert not commander.rig_safety_faulted
        for context in commander._manipulation_contexts.values():
            context._manipulator.stop_execution.assert_not_called()
            context._ur.stop_program.assert_not_called()

    def test_violation_stops_both_real_arms_and_latches(self):
        commander = _make_commander(simulate=False)
        commander._ur_safety_mode_callback(
            "left_manipulator", SafetyMode(mode=SafetyMode.VIOLATION)
        )

        with pytest.raises(URSafetyViolationError) as exc_info:
            commander.raise_if_rig_safety_faulted()
        assert exc_info.value.robot_name == "left_manipulator"
        assert exc_info.value.safety_mode == "VIOLATION"
        for context in commander._manipulation_contexts.values():
            context._manipulator.stop_execution.assert_called_once_with()
            context._ur.stop_program.assert_called_once_with(force=True)

        # Repeated status messages must not flood stop requests or replace the
        # original arm/mode that caused the session abort.
        commander._ur_safety_mode_callback(
            "right_manipulator", SafetyMode(mode=SafetyMode.FAULT)
        )
        assert commander._get_rig_safety_fault() is exc_info.value
        for context in commander._manipulation_contexts.values():
            context._manipulator.stop_execution.assert_called_once_with()
            context._ur.stop_program.assert_called_once_with(force=True)

    def test_mock_violation_cancels_execution_without_dashboard_stop(self):
        commander = _make_commander(simulate=True)
        commander._ur_safety_mode_callback(
            "right_manipulator", SafetyMode(mode=SafetyMode.VIOLATION)
        )
        assert commander.rig_safety_faulted
        for context in commander._manipulation_contexts.values():
            context._manipulator.stop_execution.assert_called_once_with()
            context._ur.stop_program.assert_not_called()

    def test_monitor_is_not_armed_during_startup_recovery(self):
        commander = _make_commander(simulate=False)
        commander._rig_safety_monitor_armed = False
        commander._ur_safety_mode_callback(
            "left_manipulator", SafetyMode(mode=SafetyMode.VIOLATION)
        )
        assert not commander.rig_safety_faulted


def test_task_guard_cancels_experiment_and_raises_safety_fault():
    fault = URSafetyViolationError("left_manipulator", "VIOLATION")
    experiment_cancelled = asyncio.Event()

    async def experiment():
        try:
            await asyncio.Event().wait()
        finally:
            experiment_cancelled.set()

    async def safety_waiter():
        await asyncio.sleep(0)
        raise fault

    async def run():
        commander = SimpleNamespace(wait_for_rig_safety_fault=safety_waiter)
        task = asyncio.create_task(experiment())
        with pytest.raises(URSafetyViolationError) as exc_info:
            await _wait_for_task_or_safety_fault(commander, task)
        assert exc_info.value is fault
        assert task.cancelled()
        assert experiment_cancelled.is_set()

    asyncio.run(run())


def test_pre_fetch_preserves_cache_at_normal_scaling():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = True
    manipulator._manipulation_state = ManipulationState.IDLE
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(return_value={})
    manipulator._get_state_goal = MagicMock(
        return_value=MagicMock(spec=RobotState)
    )
    manipulator._transition_collisions_to_allow = MagicMock(return_value=[])
    manipulator.plan_and_execute = AsyncMock(return_value=None)
    manipulator._moveit = MagicMock()

    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_12", ManipulationState.PRE_FETCH
        )
    )

    request = manipulator.plan_and_execute.await_args.args[0]
    assert request.use_cache is True
    assert request.apply_totg is True
    assert request.apply_smoothing is False
    assert request.mitigate_overshoot is False
    assert request.velocity_scaling_factor == 1.0
    assert request.acceleration_scaling_factor == 1.0


def test_small_object_26_idle_pre_fetch_has_only_local_acceleration_limit():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = False
    manipulator._manipulation_state = ManipulationState.IDLE
    manipulator._initial_pre_fetch_pending = False
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(
        return_value={
            "small_object_26": {
                "velocity_scaling_factor": 1.0,
                "acceleration_scaling_factor": 0.75,
            }
        }
    )
    manipulator._get_state_goal = MagicMock(
        return_value=MagicMock(spec=RobotState)
    )
    manipulator._transition_collisions_to_allow = MagicMock(return_value=[])
    manipulator.plan_and_execute = AsyncMock(return_value=None)
    manipulator._moveit = MagicMock()

    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_26", ManipulationState.PRE_FETCH
        )
    )

    request = manipulator.plan_and_execute.await_args.args[0]
    assert request.use_cache is True
    assert request.velocity_scaling_factor == 1.0
    assert request.acceleration_scaling_factor == 0.75


def test_missing_idle_pre_fetch_override_preserves_normal_scaling():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = False
    manipulator._manipulation_state = ManipulationState.IDLE
    manipulator._initial_pre_fetch_pending = False
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(
        side_effect=ParameterNotDeclaredException(
            ["pre_fetch_from_idle_overrides"]
        )
    )
    manipulator._get_state_goal = MagicMock(
        return_value=MagicMock(spec=RobotState)
    )
    manipulator._transition_collisions_to_allow = MagicMock(return_value=[])
    manipulator.plan_and_execute = AsyncMock(return_value=None)
    manipulator._moveit = MagicMock()

    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_12", ManipulationState.PRE_FETCH
        )
    )

    request = manipulator.plan_and_execute.await_args.args[0]
    assert request.velocity_scaling_factor == 1.0
    assert request.acceleration_scaling_factor == 1.0


def test_only_first_pre_fetch_uses_startup_acceleration_scaling():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = False
    manipulator._manipulation_state = ManipulationState.IDLE
    manipulator._initial_pre_fetch_pending = True
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(
        return_value={
            "velocity_scaling_factor": 1.0,
            "acceleration_scaling_factor": 0.3,
        }
    )
    manipulator._get_state_goal = MagicMock(
        return_value=MagicMock(spec=RobotState)
    )
    manipulator._transition_collisions_to_allow = MagicMock(return_value=[])
    manipulator.plan_and_execute = AsyncMock(return_value=None)
    manipulator._moveit = MagicMock()

    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_15", ManipulationState.PRE_FETCH
        )
    )

    first_request = manipulator.plan_and_execute.await_args.args[0]
    assert first_request.use_cache is True
    assert first_request.velocity_scaling_factor == 1.0
    assert first_request.acceleration_scaling_factor == 0.3
    assert manipulator._initial_pre_fetch_pending is False

    manipulator.plan_and_execute.reset_mock()
    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_15", ManipulationState.PRE_FETCH
        )
    )

    later_request = manipulator.plan_and_execute.await_args.args[0]
    assert later_request.velocity_scaling_factor == 1.0
    assert later_request.acceleration_scaling_factor == 1.0


def test_new_plan_is_validated_after_post_processing(monkeypatch):
    class FakePlanRequestParameters:
        planning_time = 0.25

    monkeypatch.setattr(
        plan_module, "PlanRequestParameters", FakePlanRequestParameters
    )

    interface = object.__new__(PlanAndExecuteInterface)
    interface.log = MagicMock()
    interface.param = MagicMock(return_value=1.0)
    interface._moveit = SimpleNamespace(moveit_py=object())

    raw_trajectory = object()
    processed_trajectory = object()
    response = MagicMock()
    response.__bool__.return_value = True
    response.trajectory = raw_trajectory
    planning_component = MagicMock()
    planning_component.plan.return_value = response
    params = FakePlanRequestParameters()

    interface._prepare_planning_component = MagicMock(
        return_value=(planning_component, params)
    )
    interface._post_process_trajectory = MagicMock(
        return_value=processed_trajectory
    )
    interface._validate_trajectory = MagicMock()

    request = SimpleNamespace(
        group_name="left_manipulator",
        max_attempts=1,
        exp_backoff_factor=2.0,
        planning_scene=None,
    )
    result = interface._plan_pipeline(request)
    assert result is processed_trajectory
    interface._post_process_trajectory.assert_called_once_with(
        raw_trajectory, request
    )
    interface._validate_trajectory.assert_called_once_with(
        processed_trajectory
    )


def test_default_request_runs_totg_without_ruckig():
    interface = object.__new__(PlanAndExecuteInterface)
    interface.log = MagicMock()
    raw_trajectory = object()
    timed_trajectory = object()
    interface._apply_totg = MagicMock(return_value=timed_trajectory)
    interface._apply_smoothing = MagicMock()

    request = PlanRequest(goal=PoseStamped())
    result = interface._post_process_trajectory(raw_trajectory, request)

    assert request.apply_totg is True
    assert request.apply_smoothing is False
    assert result is timed_trajectory
    interface._apply_totg.assert_called_once()
    assert interface._apply_totg.call_args.args[0] is raw_trajectory
    interface._apply_smoothing.assert_not_called()


def test_cached_trajectory_is_postprocessed_before_validation():
    interface = object.__new__(PlanAndExecuteInterface)
    interface.log = MagicMock()
    raw_trajectory = object()
    processed_trajectory = object()
    interface._trajectory_cache = SimpleNamespace(
        get_trajectories=MagicMock(return_value=[raw_trajectory])
    )
    interface._post_process_trajectory = MagicMock(
        return_value=processed_trajectory
    )
    interface._validate_trajectory = MagicMock()
    request = object()

    result = interface._get_cached_trajectory(request)

    assert result is processed_trajectory
    interface._post_process_trajectory.assert_called_once_with(
        raw_trajectory, request
    )
    interface._validate_trajectory.assert_called_once_with(
        processed_trajectory
    )


def test_postprocessed_validation_disables_native_verbose_output():
    interface = object.__new__(PlanAndExecuteInterface)
    interface.log = MagicMock()
    trajectory = MagicMock()
    interface._moveit = SimpleNamespace(
        is_path_valid=MagicMock(return_value=True)
    )

    interface._validate_trajectory(trajectory)
    interface._moveit.is_path_valid.assert_called_once_with(
        trajectory, verbose=False
    )


def test_native_planning_is_serialized_across_arm_interfaces():
    shared_lock = threading.Lock()
    first_entered = threading.Event()
    release_first = threading.Event()
    second_entered = threading.Event()

    first = object.__new__(PlanAndExecuteInterface)
    second = object.__new__(PlanAndExecuteInterface)
    for interface in (first, second):
        interface._moveit = SimpleNamespace(planning_lock=shared_lock)

    def first_plan(request, *, cancel_event):
        first_entered.set()
        assert release_first.wait(1.0)
        return object(), None

    def second_plan(request, *, cancel_event):
        second_entered.set()
        return object(), None

    first._plan_impl = MagicMock(side_effect=first_plan)
    second._plan_impl = MagicMock(side_effect=second_plan)

    async def run():
        first_task = asyncio.create_task(first.plan(goal=PoseStamped()))
        assert await asyncio.to_thread(first_entered.wait, 1.0)

        second_task = asyncio.create_task(second.plan(goal=PoseStamped()))
        await asyncio.sleep(0.05)
        assert not second_entered.is_set()

        release_first.set()
        await asyncio.gather(first_task, second_task)

    asyncio.run(run())


def test_planning_scene_mutation_waits_for_native_planning():
    planning_entered = threading.Event()
    release_planning = threading.Event()
    scene_mutated = threading.Event()

    moveit = object.__new__(MoveItInterface)
    moveit.planning_lock = threading.RLock()
    moveit.log = MagicMock()
    moveit.moveit_py = SimpleNamespace(
        get_planning_scene_monitor=lambda: SimpleNamespace(
            process_attached_collision_object=lambda _: scene_mutated.set()
        )
    )

    planner = object.__new__(PlanAndExecuteInterface)
    planner._moveit = moveit

    def blocking_plan(request, *, cancel_event):
        planning_entered.set()
        assert release_planning.wait(1.0)
        return object(), None

    planner._plan_impl = MagicMock(side_effect=blocking_plan)

    async def run():
        plan_task = asyncio.create_task(planner.plan(goal=PoseStamped()))
        assert await asyncio.to_thread(planning_entered.wait, 1.0)

        mutation_task = asyncio.create_task(
            asyncio.to_thread(
                moveit.attach_collision_object,
                "test_object",
                "left_eef",
            )
        )
        await asyncio.sleep(0.05)
        assert not scene_mutated.is_set()

        release_planning.set()
        await asyncio.gather(plan_task, mutation_task)
        assert scene_mutated.is_set()

    asyncio.run(run())


def test_detach_and_reposition_are_one_planning_scene_transaction():
    events = []

    class SceneTransaction:
        def __enter__(self):
            events.append("enter")

        def __exit__(self, exc_type, exc_value, traceback):
            events.append("exit")

    canonical_pose = PoseStamped()
    moveit = SimpleNamespace(
        planning_scene_write=lambda: SceneTransaction(),
        detach_collision_object=lambda object_id: events.append(
            ("detach", object_id)
        ),
        move_collision_object=lambda object_id, pose: events.append(
            ("move", object_id, pose)
        ),
        grid_objects_by_id={
            "small_object_0": SimpleNamespace(pose_stamped=canonical_pose)
        },
    )

    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._manipulation_state = ManipulationState.PRE_DETACH
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(return_value=1.0)
    manipulator._get_state_goal = MagicMock(return_value=PoseStamped())
    manipulator._transition_collisions_to_allow = MagicMock(return_value=[])
    manipulator.plan_and_execute = AsyncMock(return_value=None)
    manipulator._moveit = moveit

    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_0", ManipulationState.DETACH
        )
    )

    assert events == [
        "enter",
        ("detach", "small_object_0"),
        ("move", "small_object_0", canonical_pose),
        "exit",
    ]


def test_protective_stop_stops_both_real_arms_and_latches():
    commander = _make_commander(simulate=False)

    commander._ur_safety_mode_callback(
        "right_manipulator",
        SafetyMode(mode=SafetyMode.PROTECTIVE_STOP),
    )

    with pytest.raises(URSafetyViolationError) as exc_info:
        commander.raise_if_rig_safety_faulted()
    assert exc_info.value.robot_name == "right_manipulator"
    assert exc_info.value.safety_mode == "PROTECTIVE_STOP"
    for context in commander._manipulation_contexts.values():
        context._manipulator.stop_execution.assert_called_once_with()
        context._ur.stop_program.assert_called_once_with(force=True)


def test_real_execution_failure_stops_rig_and_latches():
    commander = _make_commander(simulate=False)
    error = ExecutionInterruptedError(
        "Aborted due to path tolerance violation",
        group_name="right_manipulator",
    )

    fault = commander._handle_rig_execution_fault("right_manipulator", error)

    assert isinstance(fault, RigExecutionSafetyError)
    assert commander._get_rig_safety_fault() is fault
    for context in commander._manipulation_contexts.values():
        context._manipulator.stop_execution.assert_called_once_with()
        context._ur.stop_program.assert_called_once_with(force=True)


def test_task_start_state_gate_accepts_collision_free_arms():
    commander = _make_commander(simulate=True)
    current_state = MagicMock()
    commander._moveit = SimpleNamespace(
        get_current_state=MagicMock(return_value=current_state),
        is_state_valid=MagicMock(return_value=True),
    )

    commander.validate_task_start_state()

    assert commander._moveit.is_state_valid.call_count == 2
    assert not commander.rig_safety_faulted


def test_task_start_state_collision_aborts_both_arms():
    commander = _make_commander(simulate=True)
    current_state = MagicMock()
    commander._moveit = SimpleNamespace(
        get_current_state=MagicMock(return_value=current_state),
        is_state_valid=MagicMock(side_effect=(False, True)),
    )

    with pytest.raises(RobotStateCollisionError) as exc_info:
        commander.validate_task_start_state()

    assert exc_info.value.robot_names == ("left_manipulator",)
    assert exc_info.value.phase == "task startup preflight"
    assert commander._get_rig_safety_fault() is exc_info.value
    for context in commander._manipulation_contexts.values():
        context._manipulator.stop_execution.assert_called_once_with()


@pytest.mark.parametrize(
    "invalid_robot", [None, "left_manipulator", "right_manipulator"]
)
def test_smooth_pursuit_start_only_allows_right_virtual_wall(invalid_robot):
    commander = _make_commander(simulate=True)
    right = commander._manipulation_contexts["right_manipulator"]._manipulator
    right.param = MagicMock(return_value=["right_wrist_3_link"])
    fixture = "smooth_pursuit_object"
    wall = "right_presentation_wall"
    modified = [("right_wrist_3_link", wall), (fixture, wall)]
    commander._moveit = MagicMock()
    commander._moveit.allow_collision.return_value = modified

    def is_state_valid(_state, group_name, **_kwargs):
        commander._moveit.allow_collision.assert_called_once_with(
            ["right_wrist_3_link", fixture], wall
        )
        commander._moveit.disallow_collision.assert_not_called()
        return group_name != invalid_robot

    commander._moveit.is_state_valid.side_effect = is_state_valid
    kwargs = dict(
        allow_right_presentation_wall=True, attached_object_id=fixture
    )
    if invalid_robot is None:
        commander.validate_task_start_state(**kwargs)
        assert not commander.rig_safety_faulted
    else:
        with pytest.raises(RobotStateCollisionError) as exc_info:
            commander.validate_task_start_state(**kwargs)
        assert exc_info.value.robot_names == (invalid_robot,)
    assert commander._moveit.is_state_valid.call_count == 2
    commander._moveit.disallow_collision.assert_called_once_with(
        *zip(*modified)
    )


def test_planner_start_state_collision_is_fatal_without_context_reset():
    code = MoveItErrorCodes(val=MoveItErrorCodes.START_STATE_IN_COLLISION)
    pipeline_error = PlanningPipelineError(code, group_name="left_manipulator")
    planning_error = MaxPlanningAttemptsReachedError(
        [pipeline_error], group_name="left_manipulator"
    )
    fault = RobotStateCollisionError(
        ["left_manipulator"],
        phase="motion planning",
        cause=planning_error,
    )
    context = object.__new__(ManipulationContextManager)
    context._entered_context = True
    context.log = MagicMock()
    context._manipulator = SimpleNamespace(group_name="left_manipulator")
    context._rig_state_collision_fault_handler = MagicMock(return_value=fault)
    context._reset = AsyncMock()

    with pytest.raises(RobotStateCollisionError) as exc_info:
        asyncio.run(
            context.__aexit__(
                type(planning_error),
                planning_error,
                planning_error.__traceback__,
            )
        )

    assert exc_info.value is fault
    context._rig_state_collision_fault_handler.assert_called_once_with(
        planning_error
    )
    context._reset.assert_not_awaited()
    assert not context._entered_context


def test_real_execution_error_is_not_retried():
    error = ExecutionInterruptedError(
        "Aborted due to path tolerance violation",
        group_name="right_manipulator",
    )
    fault = RigExecutionSafetyError("right_manipulator", error)
    attempts = 0

    @handle_interruptions
    async def operation(context):
        nonlocal attempts
        attempts += 1
        raise error

    context = SimpleNamespace(
        _simulate=False,
        _raise_if_rig_safety_faulted=MagicMock(),
        _rig_execution_fault_handler=MagicMock(return_value=fault),
        _safe_to_execute_condition=MagicMock(return_value=True),
        _recover_after_laser_stop=AsyncMock(),
        _laser_stop_pending=MagicMock(return_value=False),
        _laser_break_generation_value=MagicMock(return_value=0),
        param=MagicMock(return_value=3),
    )

    async def run():
        with pytest.raises(RigExecutionSafetyError) as exc_info:
            await operation(context)
        assert exc_info.value is fault

    asyncio.run(run())
    assert attempts == 1
    context._rig_execution_fault_handler.assert_called_once_with(error)


def test_real_start_state_mismatch_replans_instead_of_latching_fault():
    error = ExecutionPreventedError(
        "Trajectory start state deviates from current robot state by more "
        "than 0.02",
        group_name="left_manipulator",
    )
    attempts = 0

    @handle_interruptions
    async def operation(context):
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            raise error
        return "replanned"

    context = SimpleNamespace(
        _simulate=False,
        _raise_if_rig_safety_faulted=MagicMock(),
        _rig_execution_fault_handler=MagicMock(),
        _safe_to_execute_condition=MagicMock(return_value=True),
        _recover_after_laser_stop=AsyncMock(),
        _laser_stop_pending=MagicMock(return_value=False),
        _laser_break_generation_value=MagicMock(return_value=0),
        param=MagicMock(return_value=3),
        log=MagicMock(),
    )

    assert asyncio.run(operation(context)) == "replanned"
    assert attempts == 2
    context._rig_execution_fault_handler.assert_not_called()
    assert context._recover_after_laser_stop.await_count == 3


def test_real_start_state_mismatch_retries_remain_bounded():
    error = ExecutionPreventedError(
        "Trajectory start state mismatch",
        group_name="left_manipulator",
    )
    attempts = 0

    @handle_interruptions
    async def operation(context):
        nonlocal attempts
        attempts += 1
        raise error

    context = SimpleNamespace(
        _simulate=False,
        _raise_if_rig_safety_faulted=MagicMock(),
        _rig_execution_fault_handler=MagicMock(),
        _safe_to_execute_condition=MagicMock(return_value=True),
        _recover_after_laser_stop=AsyncMock(),
        _laser_stop_pending=MagicMock(return_value=False),
        _laser_break_generation_value=MagicMock(return_value=0),
        param=MagicMock(return_value=3),
        log=MagicMock(),
    )

    with pytest.raises(ExceptionGroup) as exc_info:
        asyncio.run(operation(context))

    assert attempts == 3
    assert len(exc_info.value.exceptions) == 3
    assert all(exc is error for exc in exc_info.value.exceptions)
    context._rig_execution_fault_handler.assert_not_called()


def test_real_pre_fetch_preserves_cache_and_normal_scaling():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = False
    manipulator._manipulation_state = ManipulationState.IDLE
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(return_value={})
    manipulator._get_state_goal = MagicMock(
        return_value=MagicMock(spec=RobotState)
    )
    manipulator._transition_collisions_to_allow = MagicMock(return_value=[])
    manipulator.plan_and_execute = AsyncMock(return_value=None)
    manipulator._moveit = MagicMock()

    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_16", ManipulationState.PRE_FETCH
        )
    )

    request = manipulator.plan_and_execute.await_args.args[0]
    assert request.use_cache is True
    assert request.planning_pipeline is None
    assert request.apply_totg is True
    assert request.apply_smoothing is False
    assert request.velocity_scaling_factor == 1.0
    assert request.acceleration_scaling_factor == 1.0


def _make_fetch_departure_manipulator(*, object_id):
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = True
    manipulator._manipulation_state = ManipulationState.POST_FETCH
    manipulator.log = MagicMock()
    override = {
        "clearance_offset": [0.22, 0.0, -0.18],
        "velocity_scaling_factor": 0.8,
        "acceleration_scaling_factor": 0.6,
    }

    def param(name):
        values = {
            "skip_fetched_on_fetch": False,
            "fetch_departure_overrides": {object_id: override},
            "planning.fetched_max_attempts": 5,
        }
        return values[name]

    manipulator.param = MagicMock(side_effect=param)
    manipulator._get_state_goal = MagicMock(
        return_value=MagicMock(spec=RobotState)
    )
    manipulator._grid_object_pose_stamped_with_offset = MagicMock(
        return_value=PoseStamped()
    )
    manipulator._transition_collisions_to_allow = MagicMock(return_value=[])
    manipulator.plan_and_execute = AsyncMock(return_value=None)
    manipulator._moveit = MagicMock()
    return manipulator


def test_configured_fetch_departure_uses_clearance_and_local_scaling():
    manipulator = _make_fetch_departure_manipulator(
        object_id="small_object_14"
    )

    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_14", ManipulationState.FETCHED
        )
    )

    assert manipulator.plan_and_execute.await_count == 2
    clearance_call, fetched_call = manipulator.plan_and_execute.await_args_list
    clearance_request = clearance_call.args[0]
    assert clearance_request.planning_pipeline == "linear"
    assert clearance_request.use_cache is False
    assert clearance_request.velocity_scaling_factor == 0.8
    assert clearance_request.acceleration_scaling_factor == 0.6
    assert clearance_call.kwargs["cache_trajectories"] is False
    manipulator._grid_object_pose_stamped_with_offset.assert_called_once_with(
        "small_object_14", [0.22, 0.0, -0.18]
    )

    fetched_request = fetched_call.args[0]
    assert fetched_request.velocity_scaling_factor == 0.8
    assert fetched_request.acceleration_scaling_factor == 0.6
    assert fetched_request.max_attempts == 5


def test_fetch_departure_override_does_not_affect_other_objects():
    manipulator = _make_fetch_departure_manipulator(
        object_id="small_object_14"
    )

    asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_12", ManipulationState.FETCHED
        )
    )

    manipulator.plan_and_execute.assert_awaited_once()
    request = manipulator.plan_and_execute.await_args.args[0]
    assert request.velocity_scaling_factor == 1.0
    assert request.acceleration_scaling_factor == 1.0
    manipulator._grid_object_pose_stamped_with_offset.assert_not_called()


def test_unspecified_pipeline_tries_ptp_before_ompl_fallback():
    interface = object.__new__(PlanAndExecuteInterface)
    interface.log = MagicMock()
    interface._moveit = SimpleNamespace(
        get_current_state=MagicMock(return_value=MagicMock(spec=RobotState)),
        planning_frame="world",
    )
    params = {
        "group_name": "left_manipulator",
        "planning.default_pose_link": "left_eef",
        "trajectory_cache.use_cached_trajectories": False,
        "planning.default_max_attempts": 3,
        "planning.default_exp_backoff_factor": 2.0,
        "planning.fast_pipeline": "ptp",
        "planning.fallback_pipeline": "aps_rrt_star",
    }
    interface.param = MagicMock(side_effect=params.__getitem__)
    trajectory = MagicMock()
    interface._plan_pipeline = MagicMock(
        side_effect=[
            PlanningError("Direct path rejected", "left_manipulator"),
            trajectory,
        ]
    )

    result, cache_kwargs = interface._plan_impl(
        PlanRequest(goal=PoseStamped(), use_cache=False)
    )

    assert result is trajectory
    assert [
        call.args[0].planning_pipeline
        for call in interface._plan_pipeline.call_args_list
    ] == ["ptp", "aps_rrt_star"]
    assert cache_kwargs[0]["request"].planning_pipeline == "aps_rrt_star"


def test_real_pre_fetch_uses_installed_fingerprint_validated_branch():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = False
    manipulator._saved_return_states = {}
    manipulator._preflight_pre_fetch_branches = {
        "small_object_16": {"right_shoulder_pan_joint": 3.4667}
    }
    manipulator._moveit = MagicMock()
    current_state = MagicMock(spec=RobotState)
    manipulator._moveit.get_current_state.return_value = current_state
    manipulator.log = MagicMock()

    def param(name):
        if name.endswith("object_overrides.small_object_16.pre_fetch"):
            return {
                "type": "joint_positions",
                "value": {"right_shoulder_pan_joint": 3.4667},
            }
        if name == "manipulation_state_goals.pre_fetch":
            return {"type": "offset", "value": [-0.05, 0.0, -0.05]}
        raise AssertionError(f"Unexpected parameter: {name}")

    manipulator.param = MagicMock(side_effect=param)

    goal = manipulator._get_state_goal(
        ManipulationState.PRE_FETCH, "small_object_16"
    )

    assert goal is current_state
    assert current_state.joint_positions == {
        "right_shoulder_pan_joint": 3.4667
    }
    current_state.update.assert_called_once_with()
    manipulator.param.assert_not_called()


@pytest.mark.parametrize("simulate", [False, True])
def test_preflight_branches_are_installed_when_authorized(
    monkeypatch, simulate
):
    object_id = "small_object_16"
    group_name = "right_manipulator"
    positions = {
        "right_shoulder_pan_joint": 3.4667,
        "right_shoulder_lift_joint": -1.2591,
    }
    manipulator = SimpleNamespace(
        group_name=group_name,
        reachable_object_ids={object_id},
        _moveit=SimpleNamespace(
            get_joint_names=MagicMock(return_value=list(positions))
        ),
    )
    commander = SimpleNamespace(
        param=MagicMock(return_value=simulate),
        log=MagicMock(),
        _manipulation_contexts={
            group_name: SimpleNamespace(_manipulator=manipulator)
        },
    )
    report = {
        "cache_version": preflight_module._CACHE_VERSION,
        "mode": "mock_planning_only",
        "objects": {
            object_id: {
                "fingerprint": "matching-fingerprint",
                "status": "PASS",
                "selected_branch": {"joint_positions": positions},
            }
        },
    }
    monkeypatch.setattr(preflight_module, "_load_cache", lambda path: report)
    monkeypatch.setattr(
        preflight_module, "_fingerprint_payload", lambda *args: {}
    )
    monkeypatch.setattr(
        preflight_module,
        "_fingerprint",
        lambda payload: "matching-fingerprint",
    )

    results = preflight_module.load_compatible_results(
        commander, allow_real_use=True
    )

    assert results["available_object_ids"] == {object_id}
    branches = results["branches_by_group"][group_name]
    assert branches == {object_id: positions}


def test_stop_all_execution_stops_both_arms():
    commander = _make_commander(simulate=True)
    commander.stop_all_execution()

    for context in commander._manipulation_contexts.values():
        context._manipulator.stop_execution.assert_called_once_with()


def test_cancelled_task_guard_stops_both_and_awaits_experiment_cleanup():
    experiment_cleaned = asyncio.Event()

    async def experiment():
        try:
            await asyncio.Event().wait()
        finally:
            await asyncio.sleep(0)
            experiment_cleaned.set()

    async def safety_waiter():
        await asyncio.Event().wait()

    async def run():
        commander = SimpleNamespace(
            wait_for_rig_safety_fault=safety_waiter,
            request_execution_shutdown=MagicMock(),
        )
        task = asyncio.create_task(experiment())
        guard = asyncio.create_task(
            _wait_for_task_or_safety_fault(commander, task)
        )
        await asyncio.sleep(0)
        guard.cancel()
        with pytest.raises(asyncio.CancelledError):
            await guard
        assert task.cancelled()
        assert experiment_cleaned.is_set()
        commander.request_execution_shutdown.assert_called_once_with()


def test_cancelled_object_task_does_not_start_cleanup_motion():
    class CancelledTask(BaseObjectInteractionTask):
        async def run_trial(self, *args, **kwargs):
            raise AssertionError("run_trial should not be called")

    task = object.__new__(CancelledTask)
    task._run_trials_asynchronously = AsyncMock(
        side_effect=asyncio.CancelledError
    )
    task._occlude_and_lock = AsyncMock()
    task._commander = SimpleNamespace()
    task.log = MagicMock()

    with pytest.raises(asyncio.CancelledError):
        asyncio.run(task.run())

    task._occlude_and_lock.assert_not_awaited()
    task.log.assert_called_once()


def test_skip_idle_return_advances_state_without_planning_motion():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._manipulation_state = ManipulationState.POST_RETURN
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(
        side_effect=lambda name: name == "skip_idle_on_return"
    )
    manipulator._get_state_goal = MagicMock()
    manipulator.plan_and_execute = AsyncMock()

    result = asyncio.run(
        manipulator._fetch_or_return_transition(
            "small_object_7", ManipulationState.IDLE
        )
    )

    assert result is None
    manipulator._get_state_goal.assert_not_called()
    manipulator.plan_and_execute.assert_not_awaited()


def test_scene_hash_changes_when_robot_link_padding_changes():
    moveit = object.__new__(MoveItInterface)
    scene_config = {"rig": {}, "grid_objects": {"object_kwargs": {}}}
    padding = {"left_eef_link": 0.01}

    def param(name):
        if name == "planning_scene":
            return scene_config
        if name == "link_padding":
            return padding
        raise AssertionError(f"Unexpected parameter: {name}")

    moveit.param = MagicMock(side_effect=param)
    first_hash = moveit.scene_hash(include_robot=False)
    padding["left_eef_link"] = 0.02
    second_hash = moveit.scene_hash(include_robot=False)
    assert first_hash != second_hash


def test_skip_idle_return_also_skips_explicit_reset_cleanup_move():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._manipulation_state = ManipulationState.IDLE
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(
        side_effect=lambda name: name == "skip_idle_on_return"
    )
    manipulator._plan_and_move_impl = AsyncMock()

    asyncio.run(
        manipulator._reset_manipulation_impl(
            reset_to_idle=True, cache_trajectories=False
        )
    )
    manipulator._plan_and_move_impl.assert_not_awaited()


def test_preflight_branch_requires_three_consecutive_full_chain_replans(
    monkeypatch,
):
    validation = {"score": {"total_joint_travel": 1.0}}
    validate = AsyncMock(
        side_effect=[validation, RuntimeError("unstable branch")]
    )
    monkeypatch.setattr(preflight_module, "_validate_branch", validate)

    async def run():
        with pytest.raises(RuntimeError, match="unstable branch"):
            await preflight_module._validate_branch_repeated(
                MagicMock(), "big_object_7", MagicMock(spec=RobotState)
            )

    asyncio.run(run())
    assert validate.await_count == 2


def test_preflight_branch_passes_only_after_all_three_replans(monkeypatch):
    validation = {"score": {"total_joint_travel": 1.0}}
    validate = AsyncMock(return_value=validation)
    monkeypatch.setattr(preflight_module, "_validate_branch", validate)

    async def run():
        result = await preflight_module._validate_branch_repeated(
            MagicMock(), "small_object_0", MagicMock(spec=RobotState)
        )
        assert result is validation

    asyncio.run(run())
    assert validate.await_count == 3


def _make_laser_context(*, ready_side_effect=False):
    context = object.__new__(ManipulationContextManager)
    context._simulate = False
    context._laser_stop_requested = threading.Event()
    context._laser_state_lock = threading.Lock()
    context._laser_is_broken = None
    context._laser_break_generation = 0
    context._force_presentation_safety = False
    context._manipulator = SimpleNamespace(
        stop_execution=MagicMock(),
        manipulation_state=ManipulationState.PRESENTED,
        presentation_region_active=True,
        group_name="right_manipulator",
    )
    is_ready = (
        AsyncMock(side_effect=ready_side_effect)
        if isinstance(ready_side_effect, list)
        else AsyncMock(return_value=ready_side_effect)
    )
    context._ur = SimpleNamespace(
        stop_program=MagicMock(),
        is_ready=is_ready,
        reset=AsyncMock(),
    )
    context._teensy = SimpleNamespace(lock_arms_and_wait=AsyncMock())
    context._safe_to_execute_condition = MagicMock(return_value=True)
    context._raise_if_rig_safety_faulted = MagicMock()
    context._rig_execution_fault_handler = MagicMock()
    context.param = MagicMock(return_value=2)
    context.log = MagicMock()
    return context


def test_laser_stop_is_idempotent_and_restarts_real_controller():
    context = _make_laser_context(ready_side_effect=[False, True])

    assert context.request_laser_safety_stop() is True
    assert context.request_laser_safety_stop() is False
    context._ur.stop_program.assert_called_once_with()

    asyncio.run(context._recover_after_laser_stop())

    context._ur.reset.assert_awaited_once_with()
    assert not context._laser_stop_pending()


def test_failed_laser_controller_restart_keeps_recovery_pending():
    context = _make_laser_context(ready_side_effect=False)
    context._ur.reset.side_effect = RuntimeError("dashboard reset failed")
    context.request_laser_safety_stop()

    with pytest.raises(RuntimeError, match="dashboard reset failed"):
        asyncio.run(context._recover_after_laser_stop())

    assert context._laser_stop_pending()


def test_real_laser_interruption_recovers_controller_and_retries_motion():
    context = _make_laser_context(ready_side_effect=[False, True, True])
    attempts = 0
    error = ExecutionInterruptedError(
        "controller stopped for safety laser",
        group_name="left_manipulator",
    )

    @handle_interruptions
    async def operation(active_context):
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            assert active_context.request_laser_safety_stop()
            raise error
        return "resumed"

    assert asyncio.run(operation(context)) == "resumed"
    assert attempts == 2
    context._ur.stop_program.assert_called_once_with()
    context._ur.reset.assert_awaited_once_with()
    context._rig_execution_fault_handler.assert_not_called()
    assert not context._laser_stop_pending()


def test_laser_generation_records_only_new_break_edges():
    context = _make_laser_context(ready_side_effect=True)

    assert context.observe_laser_state(False) == 0
    assert context.observe_laser_state(True) == 1
    assert context.observe_laser_state(True) == 1
    assert context.observe_laser_state(False) == 1
    assert context.observe_laser_state(True) == 2


def test_idle_context_observes_laser_edges_without_stopping_program():
    commander = _make_commander(simulate=False)
    contexts = {
        name: _make_laser_context(ready_side_effect=True)
        for name in ("left_manipulator", "right_manipulator")
    }
    for context in contexts.values():
        context._manipulator.executing = False
    commander._manipulation_contexts = contexts
    commander._teensy = SimpleNamespace(safe_to_execute=True)
    commander.log = MagicMock()
    msg = TeensySensor()

    for broken in (False, True, True, False, True):
        msg.is_safety_laser_broken = broken
        commander._teensy_sensor_callback(msg)

    for context in contexts.values():
        assert context._laser_break_generation_value() == 2
        context._ur.stop_program.assert_not_called()


@pytest.mark.parametrize(
    "manipulation_state",
    [ManipulationState.FETCHED, ManipulationState.PRESENTED],
)
def test_laser_stops_active_presentation_region_motion(manipulation_state):
    commander = _make_commander(simulate=False)
    context = _make_laser_context(ready_side_effect=True)
    context._manipulator.manipulation_state = manipulation_state
    context._manipulator.presentation_region_active = True
    context._manipulator.executing = True
    commander._manipulation_contexts = {"right_manipulator": context}
    commander._teensy = SimpleNamespace(safe_to_execute=False)
    commander.log = MagicMock()
    msg = TeensySensor(is_safety_laser_broken=True)

    commander._teensy_sensor_callback(msg)
    commander._teensy_sensor_callback(msg)

    context._ur.stop_program.assert_called_once_with()
    assert context._laser_stop_pending()


def test_laser_does_not_stop_fetched_motion_outside_presentation_region():
    commander = _make_commander(simulate=False)
    context = _make_laser_context(ready_side_effect=True)
    context._manipulator.manipulation_state = ManipulationState.FETCHED
    context._manipulator.presentation_region_active = False
    context._manipulator.executing = True
    commander._manipulation_contexts = {"right_manipulator": context}
    commander._teensy = SimpleNamespace(safe_to_execute=False)
    commander.log = MagicMock()
    msg = TeensySensor(is_safety_laser_broken=True)

    commander._teensy_sensor_callback(msg)

    context._ur.stop_program.assert_not_called()
    assert not context._laser_stop_pending()


def test_smooth_pursuit_gate_covers_initial_reset_and_approach(monkeypatch):
    commander = _make_commander(simulate=False)
    context = _make_laser_context(ready_side_effect=True)
    commander._manipulation_contexts = {"right_manipulator": context}
    commander._teensy = context._teensy
    context._teensy.safe_to_execute = False
    context._rig_safety_fault_getter = MagicMock(return_value=None)
    context._safe_to_execute_condition = (
        ManipulationContextManager._safe_to_execute_condition.__get__(context)
    )
    context._manipulator.presentation_region_active = False
    context._manipulator.executing = False

    async def enter(self):
        assert self.presentation_safety_required
        assert not self._safe_to_execute_condition()
        return self

    async def leave(self, *_args):
        assert self.presentation_safety_required

    monkeypatch.setattr(ManipulationContextManager, "__aenter__", enter)
    monkeypatch.setattr(ManipulationContextManager, "__aexit__", leave)

    async def run():
        async with commander.presentation_manipulation_context(
            "right_manipulator"
        ):
            assert not context._safe_to_execute_condition()
            context._teensy.safe_to_execute = True
            assert context._safe_to_execute_condition()
            context._manipulator.executing = True
            context._teensy.safe_to_execute = False
            commander._teensy_sensor_callback(
                TeensySensor(is_safety_laser_broken=True)
            )
            context._manipulator.executing = False
            raise asyncio.CancelledError

    with pytest.raises(asyncio.CancelledError):
        asyncio.run(run())
    context._ur.stop_program.assert_called_once_with()
    assert not context.presentation_safety_required


def test_one_hundred_simulated_presentation_interruptions_recover():
    commander = _make_commander(simulate=True)
    context = _make_laser_context(ready_side_effect=True)
    context._manipulator.presentation_region_active = True
    commander._manipulation_contexts = {"right_manipulator": context}
    commander._teensy = SimpleNamespace(safe_to_execute=True)
    commander.log = MagicMock()
    error = ExecutionStoppedError(
        "simulated laser stop", group_name="right_manipulator"
    )

    async def run_cycles():
        for cycle in range(100):
            attempts = 0
            context._manipulator.manipulation_state = (
                ManipulationState.FETCHED
                if cycle % 2 == 0
                else ManipulationState.PRESENTED
            )

            @handle_interruptions
            async def interrupted_motion(active_context):
                nonlocal attempts
                attempts += 1
                if attempts == 1:
                    active_context._manipulator.executing = True
                    commander._teensy.safe_to_execute = False
                    broken = TeensySensor(is_safety_laser_broken=True)
                    commander._teensy_sensor_callback(broken)
                    active_context._manipulator.executing = False
                    commander._teensy.safe_to_execute = True
                    clear = TeensySensor(is_safety_laser_broken=False)
                    commander._teensy_sensor_callback(clear)
                    raise error
                return cycle

            assert await interrupted_motion(context) == cycle
            assert attempts == 2
            assert not context._laser_stop_pending()

    asyncio.run(run_cycles())

    assert context._laser_break_generation_value() == 100
    assert context._ur.stop_program.call_count == 100
    context._ur.reset.assert_not_awaited()


def test_laser_rebreak_during_controller_reset_restarts_recovery():
    context = _make_laser_context(ready_side_effect=[False, True, False, True])
    context.observe_laser_state(False)
    context.observe_laser_state(True)
    assert context.request_laser_safety_stop()
    context.observe_laser_state(False)

    async def reset_with_one_rebreak():
        if context._ur.reset.await_count == 1:
            context.observe_laser_state(True)
            context.observe_laser_state(False)

    context._ur.reset.side_effect = reset_with_one_rebreak

    asyncio.run(context._recover_after_laser_stop())

    assert context._ur.reset.await_count == 2
    assert context._ur.stop_program.call_count == 2
    assert not context._laser_stop_pending()


def test_brief_laser_break_makes_not_safe_error_recoverable():
    context = _make_laser_context(ready_side_effect=True)
    context.observe_laser_state(False)
    attempts = 0
    error = NotSafeToExecuteError(
        "beam broke before motion started",
        group_name="right_manipulator",
    )

    @handle_interruptions
    async def operation(active_context):
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            active_context.observe_laser_state(True)
            active_context.observe_laser_state(False)
            raise error
        return "resumed"

    assert asyncio.run(operation(context)) == "resumed"
    assert attempts == 2
    context._rig_execution_fault_handler.assert_not_called()


def test_rebreak_between_recovery_and_retry_waits_until_safe():
    context = _make_laser_context(ready_side_effect=[False, True, True])
    context.observe_laser_state(False)
    safe = {"value": True}
    context._safe_to_execute_condition = MagicMock(
        side_effect=lambda: safe["value"]
    )

    async def clear_laser(*, condition):
        context.observe_laser_state(False)
        safe["value"] = True
        assert condition()

    context._teensy.lock_arms_and_wait.side_effect = clear_laser

    def break_after_recovery(message, *args, **kwargs):
        if message.startswith("Reset successful, retrying"):
            context.observe_laser_state(True)
            safe["value"] = False

    context.log.side_effect = break_after_recovery
    attempts = 0
    error = ExecutionInterruptedError(
        "controller stopped for safety laser",
        group_name="right_manipulator",
    )

    @handle_interruptions
    async def operation(active_context):
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            active_context.observe_laser_state(True)
            assert active_context.request_laser_safety_stop()
            active_context.observe_laser_state(False)
            raise error
        assert safe["value"]
        return "resumed"

    assert asyncio.run(operation(context)) == "resumed"
    assert attempts == 2
    context._teensy.lock_arms_and_wait.assert_awaited_once()
    context._rig_execution_fault_handler.assert_not_called()


def test_controller_recovery_cycles_are_bounded():
    context = _make_laser_context(ready_side_effect=False)
    error = ExecutionStoppedError(
        "laser recovery exhausted",
        group_name="right_manipulator",
    )
    fault = RigExecutionSafetyError("right_manipulator", error)
    context._rig_execution_fault_handler.return_value = fault
    context.request_laser_safety_stop()

    with pytest.raises(RigExecutionSafetyError) as exc_info:
        asyncio.run(context._recover_after_laser_stop())

    assert exc_info.value is fault
    assert context._ur.reset.await_count == 2
    assert context._laser_stop_pending()


def test_safe_to_execute_uses_region_scope_not_fetched_state():
    context = _make_laser_context(ready_side_effect=True)
    context._rig_safety_fault_getter = MagicMock(return_value=None)
    context._teensy = SimpleNamespace(safe_to_execute=False)
    context._manipulator.manipulation_state = ManipulationState.FETCHED

    context._manipulator.presentation_region_active = True
    assert not ManipulationContextManager._safe_to_execute_condition(context)

    context._manipulator.presentation_region_active = False
    assert ManipulationContextManager._safe_to_execute_condition(context)


def test_cancelled_presentation_entry_retains_region_scope():
    manipulator = _make_presentation_manipulator()
    manipulator.plan_and_execute.side_effect = asyncio.CancelledError

    with pytest.raises(asyncio.CancelledError):
        asyncio.run(manipulator._present_object_impl("small_object_0"))

    assert manipulator.presentation_region_active
    assert manipulator._presentation_region_acquired
    manipulator._moveit.release_exclusive_region.assert_not_called()


def test_unexpected_presentation_failure_retains_region_scope():
    manipulator = _make_presentation_manipulator()
    manipulator.plan_and_execute.side_effect = RuntimeError(
        "ambiguous failure"
    )

    with pytest.raises(RuntimeError, match="ambiguous failure"):
        asyncio.run(manipulator._present_object_impl("small_object_0"))

    assert manipulator.presentation_region_active
    assert manipulator._presentation_region_acquired
    manipulator._moveit.release_exclusive_region.assert_not_called()


def test_startup_attached_object_is_safety_gated_until_returned():
    manipulator = _make_presentation_manipulator(
        ManipulationState.UNINITIALIZED
    )
    manipulator._current_manipulation_id = None
    manipulator._init_attached_object = MagicMock(
        return_value="small_object_0"
    )

    async def observe_reset(*args, **kwargs):
        assert manipulator.presentation_region_active
        raise RuntimeError("stop after observing startup gate")

    manipulator._reset_object_impl = AsyncMock(side_effect=observe_reset)

    with pytest.raises(RuntimeError, match="startup gate"):
        asyncio.run(
            manipulator._reset_manipulation_impl(
                reset_to_idle=False, cache_trajectories=False
            )
        )

    assert manipulator._manipulation_state == ManipulationState.NEEDS_RESET
    assert manipulator.presentation_region_active
    assert not manipulator._presentation_region_acquired


def _make_presentation_manipulator(
    state: ManipulationState = ManipulationState.FETCHED,
):
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = True
    manipulator._manipulation_state = state
    manipulator._current_manipulation_id = "small_object_0"
    manipulator._presentation_region_active = threading.Event()
    manipulator._presentation_region_acquired = False
    manipulator.log = MagicMock()
    manipulator._validate_target_object = MagicMock()
    manipulator._get_state_goal = MagicMock(return_value="presentation-goal")
    manipulator.plan_and_execute = AsyncMock()
    manipulator._moveit = SimpleNamespace(
        acquire_exclusive_region=MagicMock(),
        release_exclusive_region=MagicMock(),
    )
    params = {
        "group_name": "right_manipulator",
        "presentation_region.region_id": "presentation_region",
        "presentation_region.robot_collision_ids": ["right_gripper"],
        "presentation_region.region_collision_ids": ["region_wall"],
        "present_overrides": {},
        "unpresent_overrides": {},
        "skip_idle_on_return": True,
    }
    manipulator.param = MagicMock(side_effect=params.__getitem__)
    return manipulator


def test_big_object_6_right_presentation_has_narrow_velocity_limit():
    manipulator = _make_presentation_manipulator()
    manipulator._current_manipulation_id = "big_object_6"
    params = {
        "group_name": "right_manipulator",
        "presentation_region.region_id": "presentation_region",
        "presentation_region.robot_collision_ids": ["right_gripper"],
        "presentation_region.region_collision_ids": ["region_wall"],
        "present_overrides": {
            "big_object_6": {
                "velocity_scaling_factor": 0.75,
                "acceleration_scaling_factor": 1.0,
            }
        },
        "unpresent_overrides": {},
        "skip_idle_on_return": True,
    }
    manipulator.param = MagicMock(side_effect=params.__getitem__)

    asyncio.run(manipulator._present_object_impl("big_object_6"))

    request = manipulator.plan_and_execute.await_args.args[0]
    assert request.goal == "presentation-goal"
    assert request.use_cache is True
    assert request.velocity_scaling_factor == 0.75
    assert request.acceleration_scaling_factor == 1.0
    assert (
        manipulator.plan_and_execute.await_args.kwargs["cache_trajectories"]
        is True
    )
    assert manipulator._manipulation_state == ManipulationState.PRESENTED


def test_other_right_presentation_preserves_normal_cache_behavior():
    manipulator = _make_presentation_manipulator()

    asyncio.run(manipulator._present_object_impl("small_object_0"))

    assert manipulator.plan_and_execute.await_args.kwargs == {
        "goal": "presentation-goal",
        "cache_trajectories": True,
    }


def test_big_object_6_right_unpresentation_has_narrow_velocity_limit():
    manipulator = _make_presentation_manipulator(ManipulationState.PRESENTED)
    manipulator._current_manipulation_id = "big_object_6"
    manipulator._presentation_region_active.set()
    manipulator._presentation_region_acquired = True
    params = {
        "group_name": "right_manipulator",
        "presentation_region.region_id": "presentation_region",
        "presentation_region.robot_collision_ids": ["right_gripper"],
        "presentation_region.region_collision_ids": ["region_wall"],
        "present_overrides": {},
        "unpresent_overrides": {
            "big_object_6": {
                "velocity_scaling_factor": 0.75,
                "acceleration_scaling_factor": 1.0,
            }
        },
        "skip_idle_on_return": True,
    }
    manipulator.param = MagicMock(side_effect=params.__getitem__)

    asyncio.run(manipulator._unpresent_object_impl("big_object_6"))

    request = manipulator.plan_and_execute.await_args.args[0]
    assert request.goal == "presentation-goal"
    assert request.use_cache is True
    assert request.velocity_scaling_factor == 0.75
    assert request.acceleration_scaling_factor == 1.0
    assert (
        manipulator.plan_and_execute.await_args.kwargs["cache_trajectories"]
        is True
    )
    assert manipulator._manipulation_state == ManipulationState.NEEDS_RESET


def test_other_right_unpresentation_preserves_normal_cache_behavior():
    manipulator = _make_presentation_manipulator(ManipulationState.PRESENTED)
    manipulator._presentation_region_active.set()
    manipulator._presentation_region_acquired = True

    asyncio.run(manipulator._unpresent_object_impl("small_object_0"))

    assert manipulator.plan_and_execute.await_args.kwargs == {
        "goal": "presentation-goal",
        "cache_trajectories": True,
    }


def test_interrupted_presentation_entry_retains_region_for_retry():
    manipulator = _make_presentation_manipulator()
    error = ExecutionStoppedError(
        "laser stopped entry", group_name="right_manipulator"
    )
    manipulator.plan_and_execute.side_effect = error

    with pytest.raises(ExecutionStoppedError):
        asyncio.run(manipulator._present_object_impl("small_object_0"))

    assert manipulator.presentation_region_active
    assert manipulator._presentation_region_acquired
    assert manipulator._manipulation_state == ManipulationState.FETCHED
    manipulator._moveit.release_exclusive_region.assert_not_called()

    manipulator.plan_and_execute = AsyncMock()
    asyncio.run(manipulator._present_object_impl("small_object_0"))

    assert manipulator._manipulation_state == ManipulationState.PRESENTED
    assert manipulator.presentation_region_active
    manipulator._moveit.acquire_exclusive_region.assert_called_once()


def test_presentation_planning_failure_releases_region():
    manipulator = _make_presentation_manipulator()
    manipulator.plan_and_execute.side_effect = PlanningError(
        "no entry path", "right_manipulator"
    )

    with pytest.raises(PlanningError):
        asyncio.run(manipulator._present_object_impl("small_object_0"))

    assert not manipulator.presentation_region_active
    assert not manipulator._presentation_region_acquired
    manipulator._moveit.release_exclusive_region.assert_called_once_with(
        "presentation_region", group_name="right_manipulator"
    )


def test_interrupted_unpresentation_retains_region_until_successful_exit():
    manipulator = _make_presentation_manipulator(ManipulationState.PRESENTED)
    manipulator._presentation_region_active.set()
    manipulator._presentation_region_acquired = True
    error = ExecutionStoppedError(
        "laser stopped exit", group_name="right_manipulator"
    )
    manipulator.plan_and_execute.side_effect = error

    with pytest.raises(ExecutionStoppedError):
        asyncio.run(manipulator._unpresent_object_impl("small_object_0"))

    assert manipulator.presentation_region_active
    assert manipulator._manipulation_state == ManipulationState.PRESENTED
    manipulator._moveit.release_exclusive_region.assert_not_called()

    manipulator.plan_and_execute = AsyncMock()
    asyncio.run(manipulator._unpresent_object_impl("small_object_0"))

    assert not manipulator.presentation_region_active
    assert manipulator._manipulation_state == ManipulationState.NEEDS_RESET
    manipulator._moveit.release_exclusive_region.assert_called_once()


def test_reset_retreats_after_interrupted_presentation_entry():
    manipulator = _make_presentation_manipulator()
    manipulator._presentation_region_active.set()
    manipulator._presentation_region_acquired = True

    async def complete_reset(*args, **kwargs):
        assert not manipulator.presentation_region_active
        manipulator._manipulation_state = ManipulationState.RESETTED

    async def complete_return(*args, **kwargs):
        manipulator._manipulation_state = ManipulationState.IDLE
        manipulator._current_manipulation_id = None

    manipulator._reset_object_impl = AsyncMock(side_effect=complete_reset)
    manipulator._return_object_impl = AsyncMock(side_effect=complete_return)

    asyncio.run(
        manipulator._reset_manipulation_impl(
            reset_to_idle=False, cache_trajectories=False
        )
    )

    assert not manipulator.presentation_region_active
    assert not manipulator._presentation_region_acquired
    manipulator._moveit.release_exclusive_region.assert_called_once()
    manipulator._reset_object_impl.assert_awaited_once()
    manipulator._return_object_impl.assert_awaited_once()


def _make_fetch_recovery_manipulator():
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator._simulate = True
    manipulator._manipulation_state = ManipulationState.POST_FETCH
    manipulator._current_manipulation_id = "big_object_4"
    manipulator.log = MagicMock()
    manipulator._validate_target_object = MagicMock()
    manipulator._validate_manipulation_state = MagicMock()
    manipulator.param = MagicMock(
        side_effect=lambda name: name == "fetch_recovery.enable"
    )
    manipulator._move_to_fetch_recovery_waypoint = AsyncMock()
    return manipulator


def test_fetched_planning_failure_uses_one_stage_recovery_then_succeeds():
    manipulator = _make_fetch_recovery_manipulator()
    error = PlanningError("no path", "left_manipulator")
    manipulator._fetch_or_return_transition = AsyncMock(
        side_effect=[error, None]
    )

    asyncio.run(manipulator._fetch_object_impl("big_object_4"))

    assert manipulator._fetch_or_return_transition.await_count == 2
    manipulator._move_to_fetch_recovery_waypoint.assert_awaited_once_with(
        "big_object_4", ManipulationState.FETCHED
    )
    assert manipulator._manipulation_state == ManipulationState.FETCHED


def test_fetch_stage_recovery_is_bounded_to_one_retry():
    manipulator = _make_fetch_recovery_manipulator()
    first = PlanningError("first failure", "left_manipulator")
    second = PlanningError("retry failure", "left_manipulator")
    manipulator._fetch_or_return_transition = AsyncMock(
        side_effect=[first, second]
    )

    with pytest.raises(PlanningError) as exc_info:
        asyncio.run(manipulator._fetch_object_impl("big_object_4"))

    assert exc_info.value is second
    assert manipulator._fetch_or_return_transition.await_count == 2
    manipulator._move_to_fetch_recovery_waypoint.assert_awaited_once_with(
        "big_object_4", ManipulationState.FETCHED
    )


@pytest.mark.parametrize(
    ("failed_state", "expected_goal"),
    [
        (ManipulationState.PRE_FETCH, "idle"),
        (ManipulationState.FETCHED, "clearance-pose"),
    ],
)
def test_fetch_recovery_waypoint_uses_five_attempts_and_is_cached(
    failed_state, expected_goal
):
    manipulator = object.__new__(ObjectManipulationInterface)
    manipulator.log = MagicMock()
    manipulator.param = MagicMock(
        return_value={
            "max_attempts": 5,
            "pre_fetch_transit_goal": "idle",
            "fetched_clearance_offset": [0.22, 0.0, -0.18],
        }
    )
    manipulator._grid_object_pose_stamped_with_offset = MagicMock(
        return_value="clearance-pose"
    )
    manipulator.plan_and_execute = AsyncMock()

    asyncio.run(
        manipulator._move_to_fetch_recovery_waypoint(
            "small_object_28", failed_state
        )
    )

    request = manipulator.plan_and_execute.await_args.args[0]
    assert request.goal == expected_goal
    assert request.max_attempts == 5
    assert (
        manipulator.plan_and_execute.await_args.kwargs["cache_trajectories"]
        is True
    )
    if failed_state == ManipulationState.FETCHED:
        manipulator._grid_object_pose_stamped_with_offset.assert_called_once_with(
            "small_object_28", [0.22, 0.0, -0.18]
        )


class _MinimalObjectTask(BaseObjectInteractionTask):
    async def run_trial(self, *args, **kwargs):
        raise AssertionError("run_trial should be replaced by the test")


def _planning_trial_exit(message, *, reached_presentation=False):
    return ManipulationContextExitedError(
        "recovered planning failure",
        recovered_error=PlanningError(message, "left_manipulator"),
        reached_presentation=reached_presentation,
    )


def test_trial_planning_failure_restarts_same_trial_immediately_once():
    task = object.__new__(_MinimalObjectTask)
    task._commander = MagicMock()
    feedback = SimpleNamespace(timeout=False)
    task._run_one_trial_attempt = AsyncMock(
        side_effect=[_planning_trial_exit("first"), feedback]
    )
    task._trial_lock = asyncio.Lock()
    task.log = MagicMock()
    spec = SimpleNamespace(
        trial_number=17,
        group_name="left_manipulator",
        object_id="small_object_11",
    )

    assert asyncio.run(task._run_one_trial(spec)) is feedback
    assert [
        c.args[0] for c in task._commander.publish_task_event.call_args_list
    ] == [
        task_events.TRIAL_ATTEMPT_RETRYING,
        task_events.TRIAL_COMPLETED,
    ]
    assert task._run_one_trial_attempt.await_count == 2
    assert all(
        call.args == (spec,)
        for call in task._run_one_trial_attempt.await_args_list
    )


def test_trial_restart_is_bounded_and_does_not_blacklist_object():
    task = object.__new__(_MinimalObjectTask)
    task._run_one_trial_attempt = AsyncMock(
        side_effect=[
            _planning_trial_exit("first"),
            _planning_trial_exit("second"),
        ]
    )
    task._trial_lock = asyncio.Lock()
    task._commander = MagicMock()
    task.log = MagicMock()
    spec = SimpleNamespace(
        trial_number=18,
        group_name="left_manipulator",
        object_id="small_object_11",
    )

    assert asyncio.run(task._run_one_trial(spec)) is None
    assert task._run_one_trial_attempt.await_count == 2
    assert [
        c.args[0] for c in task._commander.publish_task_event.call_args_list
    ] == [
        task_events.TRIAL_ATTEMPT_RETRYING,
        TaskEvent.OBJECT_MISS,
        task_events.TRIAL_FAILED,
    ]
    assert any(
        "without blacklisting" in call.args[0]
        for call in task.log.call_args_list
    )


def test_retract_failure_does_not_replay_accepted_response():
    task = object.__new__(_MinimalObjectTask)
    task._commander = MagicMock(rig_safety_faulted=False)
    task.log = MagicMock()
    feedback = SimpleNamespace(timeout=False, reaction_time=0.24)

    async def run_once(_spec):
        task._commit_behavior(feedback, response_time_s=12.24)
        raise _planning_trial_exit("retract", reached_presentation=True)

    task._run_one_trial_attempt = AsyncMock(side_effect=run_once)
    spec = SimpleNamespace(
        trial_number=21,
        group_name="left_manipulator",
        object_id="small_object_11",
    )
    assert asyncio.run(task._run_one_trial(spec)) is feedback
    task._run_one_trial_attempt.assert_awaited_once()
    assert (
        task._commander.publish_task_event.call_args.args[0]
        == task_events.TRIAL_COMPLETED
    )
    records = task._commander.publish_task_detail.call_args_list
    assert [row.args[0] for row in records] == [
        "attempt_started",
        "behavior_response",
        "attempt_ended",
    ]
    assert len({row.kwargs["attempt_id"] for row in records}) == 1
    assert records[1].kwargs["reaction_time_s"] == 0.24
    assert records[2].kwargs["status"] == "post_behavior_failure"


def test_return_failure_after_presentation_is_not_an_object_miss():
    task = object.__new__(_MinimalObjectTask)
    task._run_one_trial_attempt = AsyncMock(
        side_effect=[
            _planning_trial_exit("return", reached_presentation=True),
            _planning_trial_exit("retry"),
        ]
    )
    task._trial_lock = asyncio.Lock()
    task._commander = MagicMock()
    task.log = MagicMock()
    spec = SimpleNamespace(
        trial_number=20,
        group_name="left_manipulator",
        object_id="small_object_11",
    )

    assert asyncio.run(task._run_one_trial(spec)) is None
    assert [
        c.args[0] for c in task._commander.publish_task_event.call_args_list
    ] == [
        task_events.TRIAL_ATTEMPT_RETRYING,
        task_events.TRIAL_FAILED,
    ]


def test_nonplanning_trial_recovery_is_not_retried():
    task = object.__new__(_MinimalObjectTask)
    task._commander = MagicMock()
    error = ExecutionInterruptedError(
        "controller error", group_name="left_manipulator"
    )
    task._run_one_trial_attempt = AsyncMock(
        side_effect=ManipulationContextExitedError(
            "recovered execution failure", recovered_error=error
        )
    )
    task._trial_lock = asyncio.Lock()
    task.log = MagicMock()
    spec = SimpleNamespace(
        trial_number=19,
        group_name="left_manipulator",
        object_id="small_object_11",
    )

    assert asyncio.run(task._run_one_trial(spec)) is None
    task._run_one_trial_attempt.assert_awaited_once_with(spec)


@pytest.mark.parametrize(
    ("failure", "terminal"),
    [
        (RuntimeError("pre-reveal error"), task_events.TRIAL_FAILED),
        (asyncio.CancelledError(), task_events.TRIAL_CANCELLED),
    ],
)
def test_trial_records_one_terminal_even_when_aborted(failure, terminal):
    task = object.__new__(_MinimalObjectTask)
    task._commander = MagicMock(rig_safety_faulted=False)
    task._run_one_trial_attempt = AsyncMock(side_effect=failure)
    spec = SimpleNamespace(
        trial_number=3, group_name="left_manipulator", object_id="o"
    )
    with pytest.raises(type(failure)):
        asyncio.run(task._run_one_trial(spec))
    task._commander.publish_task_event.assert_called_once_with(
        terminal, trial_number=3, group_name="left_manipulator", object_id="o"
    )


@pytest.mark.parametrize(
    ("phase", "terminal"),
    [
        ("before_reveal", task_events.TRIAL_FAILED),
        ("during_reveal", task_events.TRIAL_CANCELLED),
        ("normal", task_events.TRIAL_COMPLETED),
        ("no_response", task_events.TRIAL_TIMED_OUT),
    ],
)
def test_pose_arrival_reveal_command_and_terminal_are_independent(
    phase, terminal
):
    task = object.__new__(_MinimalObjectTask)
    task._commander = MagicMock(rig_safety_faulted=False)
    task._trial_lock = asyncio.Lock()
    manipulator = AsyncMock()
    manipulator.current_manipulation_id = None
    task._commander.manipulation_context.return_value.__aenter__.return_value = manipulator
    task._commander.reveal_smartglass = AsyncMock()
    task._occlude_and_lock = AsyncMock()
    spec = SimpleNamespace(
        trial_number=5,
        group_name="left_manipulator",
        object_id="o",
        object_pose=object(),
    )

    async def behavior(spec, _manipulator):
        if phase == "before_reveal":
            raise RuntimeError("could not prepare stimulus")
        if phase == "during_reveal":
            task.commander.reveal_smartglass.side_effect = (
                asyncio.CancelledError
            )
        await task._command_reveal(spec)
        return SimpleNamespace(timeout=phase == "no_response")

    task.run_trial = behavior
    if phase in ("before_reveal", "during_reveal"):
        with pytest.raises(
            RuntimeError
            if phase == "before_reveal"
            else asyncio.CancelledError
        ):
            asyncio.run(task._run_one_trial(spec))
    else:
        asyncio.run(task._run_one_trial(spec))
    events = task.commander.publish_task_event.call_args_list
    expected = [TaskEvent.TRIAL_PRESENTED]
    if phase != "before_reveal":
        expected.append(task_events.SMARTGLASS_REVEAL_COMMANDED)
    if phase in ("normal", "no_response"):
        expected.append(TaskEvent.TRIAL_DEPRESENTING)
    assert [call.args[0] for call in events] == [*expected, terminal]
    assert all(
        call.kwargs
        == dict(trial_number=5, group_name="left_manipulator", object_id="o")
        for call in events
    )
    assert not task._trial_lock.locked()
