"""Main commander node orchestrating all experimental apparatus.

This module provides the Commander node, the central control point for the
tabletop experimental rig. It aggregates all interface components and provides
a high-level API for running behavioral experiments.

The Commander coordinates:
- Robot motion planning and execution (MoveIt interface)
- Safety monitoring (Teensy interface)
- Subject feedback (sound, reward, smartglass)
- Response time measurement (Flic buttons)
- Gaze tracking (Eyelink interface)
- Robot state recovery (dashboard interface)

The node supports running custom experiment coroutines that can be
specified at launch time, enabling flexible experiment protocols.

Usage:
    ros2 run tabletop_rig commander --ros-args --params-file config.yaml

    With custom experiment:
    ros2 run tabletop_rig commander --coro-module my_experiments \\
        --coro-name run_trial --coro-config config.yaml

Example:
    async with Commander() as commander:
        await commander.fetch_object("object_1")
        await commander.present_object("object_1")
        response_time = await commander.flic_response_time(
            "object_1", timeout=10.0
        )
        await commander.return_object("object_1")
"""

import argparse
import asyncio
import concurrent.futures
import functools
import importlib
import inspect
import json
import threading
import time
import traceback
from collections.abc import Callable, Coroutine, Mapping
from contextlib import (
    AbstractAsyncContextManager,
    asynccontextmanager,
    contextmanager,
    nullcontext,
)
from types import TracebackType
from typing import Any, Literal, Optional, Self

import rclpy
import rclpy.utilities
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from mingus.containers import Note
from moveit.core.robot_state import RobotState
from moveit.core.robot_trajectory import (  # type: ignore[reportMissingModuleSource]
    RobotTrajectory,
)
from moveit_msgs.msg import MoveItErrorCodes
from pydantic import ValidationError
from rclpy.duration import Duration
from rclpy.executors import (
    Executor,
    MultiThreadedExecutor,
    SingleThreadedExecutor,
)
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tabletop_interfaces.msg import TaskEvent, TeensySensor
from ur_dashboard_msgs.msg import SafetyMode

from tabletop_rig.exceptions import (
    ActionClientError,
    ExecutionError,
    ExecutionInterruptedError,
    ExecutionPreventedError,
    ExecutionRejectedError,
    ExecutionStoppedError,
    ManipulationContextExitedError,
    MaxPlanningAttemptsReachedError,
    MoveitRecoverableError,
    NotSafeToExecuteError,
    PlanningPipelineError,
    RigExecutionSafetyError,
    RigSafetyError,
    RobotStateCollisionError,
    ServiceClientError,
    URSafetyViolationError,
)
from tabletop_rig.interfaces.base import BaseInterface
from tabletop_rig.interfaces.eyelink import EyelinkInterface
from tabletop_rig.interfaces.flic import FlicInterface
from tabletop_rig.interfaces.moveit.moveit import MoveItInterface
from tabletop_rig.interfaces.moveit.object_manipulation import (
    ManipulationState,
    ObjectManipulationInterface,
)
from tabletop_rig.interfaces.moveit.requests import (
    PlanGoalT,
    PlanRequest,
    TrajectoryCacheKwargs,
)
from tabletop_rig.interfaces.sound import SoundInterface
from tabletop_rig.interfaces.teensy import TeensyInterface
from tabletop_rig.interfaces.ur import URInterface
from tabletop_rig.nodes.base import BaseNode
from tabletop_rig.safety_stream import (
    INHIBITED_STARTUP_SECONDS,
    SafetyStreamDeadline,
)
from tabletop_rig.watchdog_trial import (
    FIXED_TARGET_MOVE,
    JOINTS,
    MAX_HOLD,
    OBJECT_RESET_STEPS,
    PRESENTATION_STEPS,
    TRIAL_DEADLINE,
    WATCHDOG_REPLAN_STEPS,
    StandstillEvidence,
    WatchdogTrial,
    validate_stopped_positions,
    watchdog_replan_start,
)

_FATAL_UR_SAFETY_MODES = {
    getattr(SafetyMode, name): name
    for name in (
        "PROTECTIVE_STOP",
        "SAFEGUARD_STOP",
        "SYSTEM_EMERGENCY_STOP",
        "ROBOT_EMERGENCY_STOP",
        "VIOLATION",
        "FAULT",
        "AUTOMATIC_MODE_SAFEGUARD_STOP",
        "SYSTEM_THREE_POSITION_ENABLING_STOP",
    )
    if hasattr(SafetyMode, name)
}


def _contains_start_state_collision(error: BaseException) -> bool:
    """Return whether any nested planning failure reports an invalid start."""
    if isinstance(error, PlanningPipelineError):
        return (
            error.error_code.val == MoveItErrorCodes.START_STATE_IN_COLLISION
        )
    if isinstance(error, MaxPlanningAttemptsReachedError):
        return any(
            _contains_start_state_collision(item) for item in error.errors
        )
    if isinstance(error, BaseExceptionGroup):
        return any(
            _contains_start_state_collision(item) for item in error.exceptions
        )
    return False


def ensure_context(fn):
    if inspect.iscoroutinefunction(fn):

        @functools.wraps(fn)
        async def async_wrapper(
            self: "ManipulationContextManager | Commander", *args, **kwargs
        ):
            if not self._entered_context:
                raise RuntimeError(
                    f"{type(self).__name__} context manager not yet entered."
                )
            if self._exited_context:
                raise RuntimeError(
                    f"{type(self).__name__} context manager already exited."
                )
            return await fn(self, *args, **kwargs)

        return async_wrapper
    else:

        @functools.wraps(fn)
        def wrapper(
            self: "ManipulationContextManager | Commander", *args, **kwargs
        ):
            if not self._entered_context:
                raise RuntimeError(
                    f"{type(self).__name__} context manager not yet entered."
                )
            if self._exited_context:
                raise RuntimeError(
                    f"{type(self).__name__} context manager already exited."
                )
            return fn(self, *args, **kwargs)

        return wrapper


def _execution_shutdown_is_requested(context) -> bool:
    """The shared intentional-shutdown latch is separate from safety faults."""
    requested = getattr(context, "_execution_shutdown_requested", None)
    return requested is not None and requested.is_set()


def _raise_if_execution_shutdown_requested(context) -> None:
    # A genuine, already-latched UR safety fault always retains precedence.
    context._raise_if_rig_safety_faulted()
    if _execution_shutdown_is_requested(context):
        raise asyncio.CancelledError("Intentional task shutdown requested")


class WatchdogDispatchHeldError(ExecutionPreventedError):
    """The watchdog blocked a command before it was put on the wire."""


def _fixed_target_watchdog_request(args, kwargs, *, planning_frame, pose_link):
    """Freeze one absolute goal, never reinterpret a path or relative goal."""
    if len(args) > 1 or (args and "request" in kwargs):
        return None
    options = dict(kwargs)
    request = args[0] if args else options.pop("request", None)
    options.pop("cache_trajectories", True)
    if request is None:
        try:
            request = PlanRequest(**options)
        except ValidationError:
            return None
    elif not isinstance(request, PlanRequest) or options:
        return None
    if (
        request.start_state is not None
        or request.planning_scene is not None
        or request.path_constraints is not None
        or request.pose_link not in (None, pose_link)
        or request.planning_pipeline
        not in (None, "ptp", "aps_rrt_star", "aps_rrtc")
    ):
        return None
    goal = request.goal
    if isinstance(goal, PoseStamped):
        # Do not reinterpret a target relative to a moving frame after a stop.
        if goal.header.frame_id not in ("", planning_frame):
            return None
    elif not isinstance(goal, (str, RobotState)):
        return None
    try:
        return request.model_copy(deep=True)
    except TypeError:
        # A native goal that cannot be copied is not a restart checkpoint.
        return None


def handle_interruptions(coro_fn):
    """Decorator for methods requiring safety-checked robot execution.

    Wraps coroutines that execute robot motions to handle common errors:
    - NotSafeToExecuteError: Locks arms and waits for safety
    - Laser-related execution errors: Restores the real UR controller and
      retries from measured state
    - Non-laser real execution errors: Latches a fatal rig-wide fault

    Args:
        coro_fn: Async method to wrap.

    Returns:
        Wrapped method with retry logic.
    """

    @functools.wraps(coro_fn)
    async def wrapper(self: "ManipulationContextManager", *args, **kwargs):
        _raise_if_execution_shutdown_requested(self)
        max_attempts = self.param("interruptions.max_attempts")
        if max_attempts < 1:
            raise ValueError(
                "'interruptions.max_attempts' parameter must be at least 1"
            )
        remaining = max_attempts
        node = self.node if hasattr(self, "_node") else None
        step = coro_fn.__name__
        checkpoint = None
        retry_args = args
        retry_kwargs = kwargs
        if (
            step == "plan_and_move"
            and getattr(node, "_watchdog_trial", None) is not None
        ):
            m = self._manipulator
            request = _fixed_target_watchdog_request(
                args,
                kwargs,
                planning_frame=m._moveit.planning_frame,
                pose_link=m.default_pose_link,
            )
            if request is not None:
                checkpoint = self._fixed_target_checkpoint()
                step = FIXED_TARGET_MOVE
                retry_args = (request,)
                retry_kwargs = {
                    "cache_trajectories": kwargs.get(
                        "cache_trajectories", True
                    )
                }

        async def run_dashboard_recovery(recover):
            while True:
                if getattr(node, "_watchdog_trial", None) is not None:
                    await node.wait_watchdog_hold()
                try:
                    return await recover()
                except WatchdogDispatchHeldError:
                    # A gap can start during a conventional laser recovery.
                    # The rejected dashboard command was never submitted.
                    await node.wait_watchdog_hold()

        async def wait_until_safe(phase: str) -> None:
            """Apply the safety gate immediately before each motion attempt."""
            _raise_if_execution_shutdown_requested(self)
            if self._safe_to_execute_condition():
                return
            self._raise_if_rig_safety_faulted()
            assert self.presentation_safety_required
            self.log(
                f"Not safe to execute {phase} '{coro_fn.__name__}'. "
                f"Locking arms and waiting for safety.",
                severity="WARN",
            )
            await self._teensy.lock_arms_and_wait(
                condition=self._safe_to_execute_condition
            )
            _raise_if_execution_shutdown_requested(self)

        excs: list[Exception] = []
        while remaining > 0:
            _raise_if_execution_shutdown_requested(self)
            trial = getattr(node, "_watchdog_trial", None)
            await run_dashboard_recovery(self._recover_after_laser_stop)
            # The beam can break while the UR dashboard is being restored or
            # between attempts. Re-apply the stable-clear gate immediately
            # before every retry instead of relying on the original call's
            # one-time check.
            await wait_until_safe("before attempting")
            attempt_laser_generation = self._laser_break_generation_value()
            evidence = trial.evidence if trial is not None else None
            scope = (
                node.watchdog_step(self, step)
                if trial is not None
                else nullcontext()
            )
            entered_scope = False
            try:
                with scope as snapshot:
                    entered_scope = True
                    if trial is not None:
                        evidence, _ = snapshot
                    result = await coro_fn(self, *args, **kwargs)
                    if trial is not None:
                        await node.wait_watchdog_hold()
                    return result
            except ExecutionError as e:
                # A real controller execution failure leaves the measured arm
                # state indeterminate. Stop the whole rig instead of retrying
                # this motion or running cleanup paths from a stale state.
                # ExecutionPreventedError is different: the pre-execution
                # start-state guard rejected the trajectory before submitting
                # a controller goal, so retrying the high-level operation will
                # safely plan again from the newly measured state. A
                # laser-related failure is also recoverable even when the beam
                # has already cleared: the generation counter preserves that
                # evidence independently of the controller-restart flag.
                self._raise_if_rig_safety_faulted()
                if isinstance(
                    e,
                    (
                        ExecutionStoppedError,
                        ExecutionPreventedError,
                        NotSafeToExecuteError,
                    ),
                ):
                    # Dashboard/Ctrl-C cancels controller goals synchronously,
                    # before asyncio cancellation is necessarily delivered.
                    # Only expected stop/pre-submit errors become cancellation;
                    # unrelated execution errors still follow the fatal path.
                    _raise_if_execution_shutdown_requested(self)
                if (
                    trial is not None
                    and not entered_scope
                    and isinstance(e, WatchdogDispatchHeldError)
                ):
                    await node.wait_watchdog_hold()
                    continue
                if trial is not None and trial.evidence is not evidence:
                    if trial.restart_blocked is not None:
                        await node.wait_watchdog_hold()
                    # Only audited absolute steps may retry a goal that moved.
                    # A pre-submit rejection never moved and can plan normally.
                    if (
                        isinstance(e, ExecutionStoppedError)
                        and step in WATCHDOG_REPLAN_STEPS
                    ):
                        while True:
                            await node.wait_watchdog_hold()
                            retry_evidence = trial.evidence
                            entered_retry = False
                            try:
                                await wait_until_safe(
                                    "after watchdog hold for"
                                )
                                with node.watchdog_step(
                                    self, step
                                ) as snapshot:
                                    retry_evidence, measured = snapshot
                                    entered_retry = True
                                    if measured is None:
                                        raise RigSafetyError(
                                            "Missing watchdog replan start"
                                        )
                                    if (
                                        step == FIXED_TARGET_MOVE
                                        and self._fixed_target_checkpoint()
                                        != checkpoint
                                    ):
                                        raise RigSafetyError(
                                            "Fixed-target checkpoint changed during watchdog hold"
                                        )
                                    self.log(
                                        f"Watchdog trial: replanning {coro_fn.__name__} from measured joints",
                                        severity="WARN",
                                    )
                                    token = watchdog_replan_start.set(measured)
                                    try:
                                        result = await coro_fn(
                                            self,
                                            *retry_args,
                                            **retry_kwargs,
                                            fresh_plan=True,
                                        )
                                    finally:
                                        watchdog_replan_start.reset(token)
                                    await node.wait_watchdog_hold()
                                    return result
                            except asyncio.CancelledError:
                                raise
                            except Exception as exc:
                                self._raise_if_rig_safety_faulted()
                                if isinstance(
                                    exc,
                                    (
                                        ExecutionStoppedError,
                                        ExecutionPreventedError,
                                        NotSafeToExecuteError,
                                    ),
                                ):
                                    _raise_if_execution_shutdown_requested(
                                        self
                                    )
                                    if (
                                        trial.evidence is not retry_evidence
                                        or (
                                            not entered_retry
                                            and node._watchdog_held()
                                        )
                                    ):
                                        # A new hold, including one during the
                                        # resumed goal, needs its own evidence.
                                        continue
                                await node._wait_watchdog_operator_stop(
                                    f"watchdog trial replan/execute failed: {exc}"
                                )
                    if isinstance(
                        e, (ExecutionPreventedError, NotSafeToExecuteError)
                    ):
                        await node.wait_watchdog_hold()
                        if coro_fn.__name__ != "move":
                            continue
                    await node._wait_watchdog_operator_stop(
                        f"watchdog trial cannot retry {coro_fn.__name__}: {e}"
                    )
                laser_event_observed = (
                    self._laser_stop_pending()
                    or not self._safe_to_execute_condition()
                    or self._laser_break_generation_value()
                    != attempt_laser_generation
                )
                prevented_before_submission = isinstance(
                    e, ExecutionPreventedError
                )
                if (
                    not self._simulate
                    and not laser_event_observed
                    and not prevented_before_submission
                ):
                    raise self._rig_execution_fault_handler(e) from e
                excs.append(e)
                self.log(
                    f"Caught exception while running '{coro_fn.__name__}' | "
                    f"{type(e).__name__}: {e}",
                    severity="WARN",
                )
                self.log(
                    f"Traceback: \n {' '.join(traceback.format_tb(e.__traceback__))}",
                    severity="DEBUG",
                )

                remaining -= 1

                if remaining <= 0:
                    break

                await run_dashboard_recovery(self._recover_after_laser_stop)
                if isinstance(
                    e,
                    (
                        NotSafeToExecuteError,
                        ExecutionInterruptedError,
                        ExecutionStoppedError,
                    ),
                ):
                    await wait_until_safe("during interruption handling for")

                if isinstance(
                    e,
                    (
                        ExecutionRejectedError,
                        ExecutionInterruptedError,
                        ExecutionStoppedError,
                    ),
                ):
                    ready = await self._ur.is_ready()
                    if not ready:
                        _raise_if_execution_shutdown_requested(self)
                        self.log(
                            f"Dashboard not ready during interrupting handling "
                            f"while running '{coro_fn.__name__}'. Resetting UR "
                            f"interface.",
                            severity="WARN",
                        )
                        await run_dashboard_recovery(self._ur.reset)

                self.log(
                    f"Reset successful, retrying '{coro_fn.__name__}' {remaining} more times",
                    severity="WARN",
                )

        if len(excs) == 1:
            raise excs[0]
        if len(excs) > 1:
            raise ExceptionGroup(
                f"Failed to reset commander after {max_attempts} attempts",
                excs,
            )

    return wrapper


class ManipulationContextManager(BaseInterface):
    """Manages robot manipulation state for a single arm with safety.

    Aggregates the MoveIt interface, UR dashboard interface, and
    object manipulation interface for coordinated control of a single
    robot arm. Handles safety checks and error recovery.

    Attributes:
        _ur: UR robot interface.
        _manipulator: Object manipulation interface.
        _teensy: Safety and I/O interface (shared).
        _initial_reset: Whether the initial reset has been performed.
        _entered_context: Whether the context manager has been entered.
        _exited_context: Whether the context manager has been exited.
    """

    def __init__(
        self,
        node: BaseNode,
        name: str,
        *,
        simulate: bool,
        moveit_interface: MoveItInterface,
        teensy_interface: TeensyInterface,
        rig_safety_fault_getter: Callable[[], RigSafetyError | None],
        rig_execution_fault_handler: Callable[
            [ExecutionError], RigSafetyError
        ],
        rig_state_collision_fault_handler: Callable[
            [BaseException], RigSafetyError
        ],
        ur_interface_name: str,
        manipulation_interface_name: str,
        parameter_fallback_prefix: Optional[str] = None,
        execution_shutdown_requested: threading.Event | None = None,
        watchdog_storage_scope: Callable[[str], AbstractAsyncContextManager]
        | None = None,
    ):
        self._execution_shutdown_requested = (
            execution_shutdown_requested
            if execution_shutdown_requested is not None
            else threading.Event()
        )
        self._ur = URInterface(
            node,
            ur_interface_name,
            simulate=simulate,
            parameter_fallback_prefix="common_ur_interface",
        )
        self._manipulator = ObjectManipulationInterface(
            node,
            manipulation_interface_name,
            simulate=simulate,
            moveit_interface=moveit_interface,
            safe_to_execute_condition=self._safe_to_execute_condition,
            parameter_fallback_prefix="common_manipulation_interface",
            execution_shutdown_requested=self._execution_shutdown_requested,
            watchdog_storage_scope=watchdog_storage_scope,
        )
        super().__init__(
            node, name, parameter_fallback_prefix=parameter_fallback_prefix
        )

        self._teensy = teensy_interface
        self._simulate = simulate
        self._rig_safety_fault_getter = rig_safety_fault_getter
        self._rig_execution_fault_handler = rig_execution_fault_handler
        self._rig_state_collision_fault_handler = (
            rig_state_collision_fault_handler
        )
        self._laser_stop_requested = threading.Event()
        self._laser_state_lock = threading.Lock()
        self._laser_is_broken: bool | None = None
        self._laser_break_generation = 0
        self._force_presentation_safety = False

        self._initial_reset = False
        self._entered_context = False

        # For compatibility with ensure_context, unused because this context
        # manager is reentrant
        self._exited_context = False

    @property
    def presentation_safety_required(self) -> bool:
        return (
            self._force_presentation_safety
            or self._manipulator.presentation_region_active
        )

    def _safe_to_execute_condition(self) -> bool:
        return self._rig_safety_fault_getter() is None and (
            not self.presentation_safety_required
            or self._teensy.safe_to_execute
        )

    def _raise_if_rig_safety_faulted(self) -> None:
        fault = self._rig_safety_fault_getter()
        if fault is not None:
            raise fault

    def _laser_stop_pending(self) -> bool:
        """Whether this arm's UR program was stopped for a laser event."""
        return self._laser_stop_requested.is_set()

    def observe_laser_state(self, is_broken: bool) -> int:
        """Record every clear-to-broken edge and return its generation.

        The generation is deliberately independent of whether this arm is
        executing. A break can occur while its UR program is being restored,
        when there is no active trajectory for the callback to cancel.
        """
        with self._laser_state_lock:
            if is_broken and self._laser_is_broken is not True:
                self._laser_break_generation += 1
            self._laser_is_broken = is_broken
            return self._laser_break_generation

    def _laser_break_generation_value(self) -> int:
        """Return the latest observed laser-break generation."""
        with self._laser_state_lock:
            return self._laser_break_generation

    def _complete_laser_recovery_if_unchanged(self, generation: int) -> bool:
        """Acknowledge recovery only if no newer break was observed."""
        with self._laser_state_lock:
            if self._laser_break_generation != generation:
                return False
            self._laser_stop_requested.clear()
            return True

    def request_laser_safety_stop(self) -> bool:
        """Stop this arm once and remember that dashboard recovery is needed.

        Returns True only for the callback that issued the stop, preventing the
        100 Hz Teensy stream from flooding the dashboard service and logs.
        """
        if self._laser_stop_requested.is_set():
            return False
        self._laser_stop_requested.set()
        if self._simulate:
            self._manipulator.stop_execution()
        else:
            self._ur.stop_program()
        return True

    async def _recover_after_laser_stop(self) -> None:
        """Restore the UR external-control program after the laser clears.

        The laser callback intentionally stops the dashboard program, which
        deactivates the scaled trajectory controller. Waiting for the beam to
        clear is therefore insufficient: the program must be replayed before
        the next trajectory goal is submitted.
        """
        max_recovery_attempts = self.param(
            "interruptions.max_controller_recovery_attempts"
        )
        if max_recovery_attempts < 1:
            raise ValueError(
                "'interruptions.max_controller_recovery_attempts' parameter "
                "must be at least 1"
            )

        recovery_attempt = 0
        while self._laser_stop_requested.is_set():
            if not self._safe_to_execute_condition():
                await self._teensy.lock_arms_and_wait(
                    condition=self._safe_to_execute_condition
                )
            self._raise_if_rig_safety_faulted()

            # Snapshot after the stable-clear wait. If the generation changes
            # at any point during dashboard recovery, the restored program is
            # stopped again and the complete recovery is repeated.
            recovery_generation = self._laser_break_generation_value()

            if self._simulate:
                if self._safe_to_execute_condition() and (
                    self._complete_laser_recovery_if_unchanged(
                        recovery_generation
                    )
                ):
                    return
                continue

            recovery_attempt += 1
            if recovery_attempt > max_recovery_attempts:
                error = ExecutionStoppedError(
                    "Laser controller recovery did not remain safe and ready "
                    f"after {max_recovery_attempts} attempts",
                    group_name=self._manipulator.group_name,
                )
                raise self._rig_execution_fault_handler(error) from error

            self.log(
                "Safety laser clear and stable; verifying UR program and "
                "controller readiness before resuming motion",
                severity="WARN",
            )
            if not await self._ur.is_ready():
                _raise_if_execution_shutdown_requested(self)
                await self._ur.reset()

            controller_ready = await self._ur.is_ready()
            safety_ready = self._safe_to_execute_condition()
            generation_unchanged = (
                self._laser_break_generation_value() == recovery_generation
            )
            if (
                controller_ready
                and safety_ready
                and generation_unchanged
                and self._complete_laser_recovery_if_unchanged(
                    recovery_generation
                )
            ):
                return

            # reset() may have replayed external_control.urp before a newer
            # break was observed. Stop it again before waiting/retrying so no
            # trajectory can be accepted from a stale recovery cycle.
            if controller_ready:
                self._ur.stop_program()
            reasons = []
            if not controller_ready:
                reasons.append("UR controller not ready")
            if not safety_ready:
                reasons.append("safety conditions not stable")
            if not generation_unchanged:
                reasons.append("newer laser break observed")
            self.log(
                "Laser recovery must restart: " + ", ".join(reasons),
                severity="WARN",
            )

    @property
    @ensure_context
    def current_manipulation_id(self) -> str | None:
        """Get the ID of the currently manipulated object.

        Returns:
            Object ID if manipulating, None otherwise.
        """
        return self._manipulator.current_manipulation_id

    @property
    @ensure_context
    def manipulation_state(self) -> ManipulationState:
        """Get the current manipulation state (idle/fetched/presented).

        Returns:
            Current ManipulationState enum value.
        """
        return self._manipulator.manipulation_state

    @ensure_context
    async def manually_attach_object(self, object_id: str) -> None:
        """Attach a non-grid object to the robot end-effector.

        Used when the robot already has an object grasped and the planning
        scene needs updating.

        Args:
            object_id: ID of the collision object to attach.
        """
        await self._manipulator.manually_attach_object(object_id)

    @ensure_context
    async def manually_detach_object(self, object_id: str) -> None:
        """Detach a non-grid object from the robot end-effector

        Used when a previously manually attached object has been
        detached by hand and the planning scene needs updating.

        Args:
            object_id: ID of the currently attached collision object to detach.
        """
        await self._manipulator.manually_detach_object(object_id)

    @ensure_context
    async def plan(self, *args, **kwargs) -> RobotTrajectory:
        """Plan a trajectory to the specified goal.

        Generates a motion plan without executing it. Useful for
        previewing trajectories or caching plans for later execution.

        Args:
            *args: Positional arguments passed to MoveItInterface.plan.
            **kwargs: Keyword arguments passed to MoveItInterface.plan.

        Returns:
            Planned trajectory, or None if planning failed.
        """
        trajectory, _ = await self._manipulator.plan(*args, **kwargs)
        return trajectory

    @ensure_context
    @handle_interruptions
    async def move(self, *args, **kwargs) -> None:
        """Execute a previously planned trajectory.

        Args:
            *args: Positional arguments passed to MoveItInterface.execute.
            **kwargs: Keyword arguments passed to MoveItInterface.execute.

        Raises:
            ExecutionError: If trajectory execution fails.
            NotSafeToExecuteError: If safety conditions not met.
        """
        await self._manipulator.move(*args, **kwargs)

    @ensure_context
    @handle_interruptions
    async def plan_and_move(self, *args, fresh_plan=False, **kwargs) -> None:
        """Plan and execute a motion to the specified goal.

        Combines planning and execution in a single call. Uses the
        trajectory cache when available.

        Args:
            *args: Positional arguments passed to MoveItInterface.
            **kwargs: Keyword arguments passed to MoveItInterface.

        Raises:
            PlanningError: If motion planning fails.
            ExecutionError: If trajectory execution fails.
            NotSafeToExecuteError: If safety conditions not met.
        """
        if fresh_plan:
            if (
                watchdog_replan_start.get() is None
                or len(args) != 1
                or not isinstance(args[0], PlanRequest)
            ):
                raise RigSafetyError(
                    "Missing measured start or fixed target for recovery"
                )
            m = self._manipulator
            m._validate_manipulation_state()
            args = (args[0].model_copy(update={"use_cache": False}),)
            kwargs["cache_trajectories"] = False
        await self._manipulator.plan_and_move(*args, **kwargs)

    def _fixed_target_checkpoint(self):
        """The same manipulation and presentation scope must survive a stop."""
        m = self._manipulator
        return (
            m.manipulation_state,
            m.current_manipulation_id,
            m._get_attached_object_id(),
            self.presentation_safety_required,
        )

    @ensure_context
    @handle_interruptions
    async def fetch_object(self, object_id: str):
        """Fetch an object from its mount.

        The robot moves to the object's mount, attaches the object, and moves
        to the object's stagin area.

        Args:
            object_id: The ID of the object to fetch

        Raises:
            ValueError: If the object ID is not a valid collision object
            PlanningError: If the planning fails
            ExecutionError: If the execution fails
        """
        await self._manipulator.fetch_object(object_id)

    @ensure_context
    @handle_interruptions
    async def present_object(self, object_id: str, *, fresh_plan=False):
        """Move object from staging area to presentation area.

        Args:
            object_id: The ID of the object to present.

        Raises:
            PlanningError: If motion planning fails.
            ExecutionError: If motion execution fails.
            NotSafeToExecuteError: If safety conditions not met.
        """
        if fresh_plan:
            await self._manipulator.present_object(object_id, fresh_plan=True)
        else:
            await self._manipulator.present_object(object_id)

    @ensure_context
    @handle_interruptions
    async def unpresent_object(self, object_id: str, *, fresh_plan=False):
        """Move object from presentation area back to staging area.

        Args:
            object_id: The ID of the object to unpresent.

        Raises:
            PlanningError: If motion planning fails.
            ExecutionError: If motion execution fails.
            NotSafeToExecuteError: If safety conditions not met.
        """
        if fresh_plan:
            await self._manipulator.unpresent_object(
                object_id, fresh_plan=True
            )
        else:
            await self._manipulator.unpresent_object(object_id)

    @ensure_context
    @handle_interruptions
    async def reset_object(self, object_id: str, *, fresh_plan=False):
        """Reset the object using its associated reset configuration.

        Args:
            object_id: The ID of the object to reset.

        Raises:
            RuntimeError: If exactly one object is not attached.
            PlanningError: If motion planning fails.
            ExecutionError: If motion execution fails.
            NotSafeToExecuteError: If safety conditions not met.
        """
        if fresh_plan:
            await self._manipulator.reset_object(object_id, fresh_plan=True)
        else:
            await self._manipulator.reset_object(object_id)

    @ensure_context
    @handle_interruptions
    async def return_object(self, object_id: str):
        """Return the currently attached object to its mount.

        Raises:
            RuntimeError: If exactly one object is not attached
            PlanningError: If the planning fails
            ExecutionError: If the execution fails
        """
        await self._manipulator.return_object(object_id)

    @ensure_context
    @handle_interruptions
    async def reset_manipulation(self, *, reset_to_idle: bool = False) -> None:
        """Reset robot manipulation state.

        If manipulating a grid object (aka not a manually attached object),
        reset and return the grid object to its mount if necessary.

        Then, move to idle position.
        """
        if getattr(self.node, "_watchdog_trial", None) is not None:
            await self._manipulator.reset_manipulation(
                reset_to_idle=reset_to_idle,
                reset_sequence=self._reset_during_cleanup,
            )
        else:
            await self._manipulator.reset_manipulation(
                reset_to_idle=reset_to_idle
            )

    @handle_interruptions
    async def _reset_during_cleanup(
        self,
        object_id: str,
        cache_trajectories: bool,
        *,
        fresh_plan=False,
    ) -> None:
        """Recover the reset itself without repeating the outer cleanup."""
        m = self._manipulator
        if fresh_plan and (
            m.manipulation_state is not ManipulationState.PRE_RESET
            or m._last_pre_reset_state is None
            or m.current_manipulation_id != object_id
            or m._get_attached_object_id() != object_id
        ):
            raise RigSafetyError(
                f"Cannot verify interrupted reset checkpoint for {object_id}"
            )
        # reset_manipulation already holds the arm's manipulation lock.
        await m._reset_object_impl(
            object_id,
            cache_trajectories=cache_trajectories,
            fresh_plan=fresh_plan,
            reset_approach=self._reset_approach,
        )

    @handle_interruptions
    async def _reset_approach(
        self, object_id: str, goal: PlanGoalT, *, fresh_plan: bool = False
    ) -> list[TrajectoryCacheKwargs] | None:
        """Retry just the approach, while the outer cleanup keeps its state."""
        return await self._manipulator._plan_reset_approach(
            object_id, goal, fresh_plan=fresh_plan
        )

    async def _reset(
        self,
        *,
        reset_to_idle: bool,
    ) -> None:
        """Reset the robot to a known good state.

        Performs a full reset sequence: locks arms, waits for safety,
        resets the UR dashboard, and optionally moves to a goal pose.
        Retries automatically on recoverable errors.

        Args:
            reset_to_idle: Whether or not to return to idle state after
                resetting

        Raises:
            asyncio.TimeoutError: If reset not completed within timeout.
        """
        self.log("Resetting manipulation")
        self._raise_if_rig_safety_faulted()

        max_attempts = self.param("reset.max_attempts")
        if max_attempts < 1:
            raise ValueError(
                "'reset.max_attempts' parameter must be at least 1"
            )

        remaining = max_attempts

        excs: list[Exception] = []
        while remaining > 0:
            try:
                self._raise_if_rig_safety_faulted()
                if self.presentation_safety_required:
                    await self._teensy.set_smartglass(reveal=False)

                if not self._safe_to_execute_condition():
                    self._raise_if_rig_safety_faulted()
                    assert self.presentation_safety_required
                    self.log(
                        "Not safe to execute during manipulation context reset. "
                        "Locking arms and waiting for safety.",
                        severity="WARN",
                    )
                    await self._teensy.lock_arms_and_wait(
                        condition=self._safe_to_execute_condition
                    )

                ready = await self._ur.is_ready()
                if not ready:
                    _raise_if_execution_shutdown_requested(self)
                    self.log(
                        "Dashboard not ready during manipulation context reset. "
                        "Resetting UR interface for before retrying",
                        severity="WARN",
                    )
                    await self._ur.reset()

                await self._manipulator.reset_manipulation(
                    reset_to_idle=reset_to_idle, cache_trajectories=False
                )

                return
            except (
                ServiceClientError,
                ActionClientError,
                MoveitRecoverableError,
            ) as e:
                assert (
                    not isinstance(e, MoveitRecoverableError)
                    or e.group_name == self._manipulator.group_name
                )

                excs.append(e)
                self.log(
                    f"Caught exception while resetting manipulation context | "
                    f"{type(e).__name__}: {e}",
                    severity="WARN",
                )
                self.log(
                    f"Traceback: \n {' '.join(traceback.format_tb(e.__traceback__))}",
                    severity="DEBUG",
                )

                remaining -= 1

                if remaining > 0:
                    self.log(f"Retrying {remaining} more times")

        if len(excs) == 1:
            raise excs[0]
        elif len(excs) > 1:
            raise ExceptionGroup(
                f"Failed to reset manipulation after {remaining} attempts",
                excs,
            )

        assert False

    def _parse_group_names(self, exc: Exception) -> set[str]:
        group_names: set[str] = set()
        if isinstance(exc, MoveitRecoverableError):
            group_names.add(exc.group_name)
        elif isinstance(exc, ExceptionGroup):
            for e in exc.exceptions:
                group_names |= self._parse_group_names(e)
        else:
            assert False

        return group_names

    async def __aenter__(self) -> Self:
        """Enter the async context manager.

        Initializes MoveIt and resets the commander to the idle state.

        Returns:
            The Commander instance.
        """
        self.log("Entering manipulation context manager", severity="DEBUG")

        if self._entered_context:
            raise RuntimeError(
                "Cannot reenter manipulation context until it has been exited"
            )

        if not self._initial_reset:
            await self._reset(reset_to_idle=False)
            self._initial_reset = True

        self._entered_context = True

        return self

    async def __aexit__(
        self,
        exc_type: Optional[type[BaseException]],
        exc_value: Optional[BaseException],
        exc_tb: Optional[TracebackType],
    ) -> bool | None:
        """Exit the async context manager.

        Handles recoverable errors by resetting the commander.
        Always cleans up MoveIt resources.

        Args:
            exc_type: Exception type if an exception occurred.
            exc_value: Exception instance if an exception occurred.
            exc_tb: Traceback if an exception occurred.

        Returns:
            True if a recoverable error was handled, False otherwise.
        """
        try:
            self.log("Exiting manipulation context manager", severity="DEBUG")

            if exc_type is not None:
                unrecoverable_excs: ExceptionGroup | None = None
                if isinstance(exc_value, ExceptionGroup):
                    exc_value, unrecoverable_excs = exc_value.split(
                        MoveitRecoverableError
                    )
                    if exc_value is None:
                        return False
                elif not isinstance(exc_value, MoveitRecoverableError):
                    return False

                if _contains_start_state_collision(exc_value):
                    raise self._rig_state_collision_fault_handler(
                        exc_value
                    ) from exc_value

                self.log(
                    f"Caught recoverable exception(s) in manipulation context | "
                    f"{exc_type.__name__}: {exc_value}",
                    severity="ERROR",
                )
                self.log(
                    f"Traceback: \n {' '.join(traceback.format_tb(exc_tb))}",
                    severity="DEBUG",
                )
                if isinstance(exc_value, ExceptionGroup):
                    self.log("ExceptionGroup subexceptions:", severity="ERROR")
                    for e in exc_value.exceptions:
                        self.log(f"{type(e).__name__}: {e}", severity="ERROR")
                        self.log(
                            f"Traceback: \n {' '.join(traceback.format_tb(e.__traceback__))}",
                            severity="DEBUG",
                        )

                group_names = self._parse_group_names(exc_value)

                if self._manipulator.group_name in group_names:
                    group_names.remove(self._manipulator.group_name)
                    await self._reset(reset_to_idle=True)

                if len(group_names) > 0:
                    self.log(
                        f"Exception(s) caught in this manipulation "
                        f"context have different joint model group "
                        f"name! Expected {self._manipulator.group_name}, "
                        f"got {group_names}",
                        severity="WARN",
                    )
                    return False

                if unrecoverable_excs is not None:
                    return False

                raise ManipulationContextExitedError(
                    "Successfully handled recoverable errors",
                    recovered_error=exc_value,
                ) from exc_value

            return False
        finally:
            self._entered_context = False


class Commander(BaseNode):
    """Main commander node coordinating all experimental apparatus.

    The Commander is the top-level control node that aggregates all
    hardware interfaces and provides a unified API for running experiments.
    It handles safety interlocks, error recovery, and coordinates between
    subsystems.

    Use as an async context manager for automatic setup and cleanup:
        async with Commander() as commander:
            await commander.plan_and_move(...)

    Attributes:
        sound: Audio feedback interface.
        teensy: Microcontroller interface for safety and I/O.
        flic: Bluetooth button interface for response times.
        eyelink: Eye tracker interface for gaze monitoring.
        dashboard: UR robot dashboard interface.
        moveit: Motion planning and execution interface.
    """

    required_params: set[str] = BaseNode.required_params | {
        "simulate",
        "smooth_pursuit",
        "flic",
        "sound_interface",
        "teensy_interface",
        "common_ur_interface",
        "left_ur_interface",
        "right_ur_interface",
        "common_manipulation_interface",
        "left_manipulation_interface",
        "right_manipulation_interface",
        "common_manipulation_context_interface",
    }

    ###########################################################################
    ########## Initialization #################################################
    ###########################################################################

    def __init__(self):
        """Initialize the Commander node with all interfaces.

        Creates all hardware interface objects and connects to the
        MoveIt motion planning system.
        """
        super().__init__(
            "commander", automatically_declare_parameters_from_overrides=True
        )

        self._task_event_publisher = self.create_publisher(
            TaskEvent,
            "/tabletop/task_event",
            QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=5000,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self._task_session_id = ""
        self._task_detail_publisher = self.create_publisher(
            String,
            "/tabletop/task_detail",
            QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=256,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self._active_trial_details: dict[str, dict] = {}
        self._last_sync_on_ns = 0
        self._operator_stop_lock = threading.Lock()
        self._operator_stop_future: concurrent.futures.Future | None = None
        self._execution_shutdown_requested = threading.Event()
        self._robot_dispatch_lock = threading.Lock()
        self._sensor_deadline = SafetyStreamDeadline(
            self.param("teensy_interface.safe_to_execute.max_sensor_delay")
        )
        self._defer_startup_recovery = False
        self._sensor_watchdog_thread: threading.Thread | None = None
        self._watchdog_trial = None

        self._sound = SoundInterface(self, "sound_interface")
        self._teensy = TeensyInterface(
            self,
            "teensy_interface",
            additional_subscription_callback=self._teensy_sensor_callback,
        )
        self._flic = FlicInterface(self, "flic_interface")
        self._eyelink = EyelinkInterface(self, "eyelink_interface")

        self._moveit = MoveItInterface(self, "moveit_interface")

        self._rig_safety_fault_lock = threading.Lock()
        self._rig_safety_fault: RigSafetyError | None = None
        self._rig_safety_monitor_armed = False
        self._rig_safety_event: asyncio.Event | None = None
        self._rig_safety_loop: asyncio.AbstractEventLoop | None = None

        # self._urs: dict[str, URInterface] = {}
        # self._manipulators: dict[str, ObjectManipulationInterface] = {}
        self._manipulation_contexts: dict[str, ManipulationContextManager] = {}

        for robot_name, interface_names in self.param(
            "robot_interface_names"
        ).items():
            manipulation_context = ManipulationContextManager(
                self,
                interface_names["manipulation_context_interface_name"],
                simulate=self.param("simulate"),
                moveit_interface=self._moveit,
                teensy_interface=self._teensy,
                rig_safety_fault_getter=self._get_rig_safety_fault,
                rig_execution_fault_handler=functools.partial(
                    self._handle_rig_execution_fault, robot_name
                ),
                rig_state_collision_fault_handler=functools.partial(
                    self._handle_rig_state_collision_fault, robot_name
                ),
                ur_interface_name=interface_names["ur_interface_name"],
                manipulation_interface_name=interface_names[
                    "manipulation_interface_name"
                ],
                parameter_fallback_prefix="common_manipulation_context_interface",
                execution_shutdown_requested=self._execution_shutdown_requested,
                watchdog_storage_scope=self.watchdog_storage_motion,
            )
            # self._urs[robot_name] = ur_interface
            # self._manipulators[robot_name] = manipulation_interface
            self._manipulation_contexts[robot_name] = manipulation_context

        self._operator_stop_service = self.create_service(
            Trigger,
            "/tabletop/stop",
            self._operator_stop_callback,
        )

        # The io/status controller publishes safety changes immediately. Keep
        # subscriptions at Commander scope so one arm can abort the complete
        # dual-arm session without service polling or execution-timeout delay.
        self._safety_mode_subscriptions = []
        for robot_name, context in self._manipulation_contexts.items():
            ur_namespace = str(context._ur.param("namespace")).strip("/")
            topic = f"/{ur_namespace}_io_and_status_controller/safety_mode"
            self._safety_mode_subscriptions.append(
                self.create_subscription(
                    SafetyMode,
                    topic,
                    functools.partial(
                        self._ur_safety_mode_callback, robot_name
                    ),
                    10,
                )
            )

        self._initial_reset = False
        self._entered_context = False
        self._exited_context = False

        self.log("Commander initialized")

    def publish_task_event(
        self,
        event_type: int,
        *,
        session_id: str | None = None,
        trial_number: int = -1,
        group_name: str = "",
        object_id: str = "",
    ) -> None:
        """Publish one low-rate lifecycle event for session diagnostics."""
        if session_id is not None:
            self._task_session_id = session_id
        message = TaskEvent()
        message.header.stamp = self.get_clock().now().to_msg()
        message.event_type = int(event_type)
        message.session_id = self._task_session_id
        message.trial_number = int(trial_number)
        message.group_name = group_name
        message.object_id = object_id
        self._task_event_publisher.publish(message)

    @property
    def task_session_id(self) -> str:
        """Identifier shared by all events from the active task session."""
        return self._task_session_id

    def publish_task_detail(self, kind: str, **fields) -> None:
        """Low-rate structured records without changing the TaskEvent schema."""
        if kind == "attempt_started":
            self._active_trial_details[fields["group_name"]] = fields
        elif kind == "attempt_ended":
            group = fields["group_name"]
            current = self._active_trial_details.get(group, {})
            if current.get("attempt_id") == fields["attempt_id"]:
                self._active_trial_details.pop(group, None)
        try:
            record = {
                "version": 1,
                "kind": kind,
                "session_id": self.task_session_id,
                "time_ns": self.get_clock().now().nanoseconds,
                **fields,
            }
            self._task_detail_publisher.publish(
                String(data=json.dumps(record, allow_nan=False))
            )
        except Exception as exc:
            self.log(
                f"Could not publish structured task detail {kind}: {exc}",
                severity="WARN",
            )

    async def acknowledge_task_events(self) -> bool:
        """Bounded DDS acknowledgment before the recorder closes the bag."""
        for publisher in (
            self._task_event_publisher,
            self._task_detail_publisher,
        ):
            if not await asyncio.to_thread(
                publisher.wait_for_all_acked, Duration(seconds=0.5)
            ):
                return False
        return True

    @contextmanager
    def guard_robot_dispatch(self, *, trajectory_group: str | None = None):
        """Serialize the synchronous wire send against fatal and operator stops.

        Only the arm's trajectory client identifies a group. Dashboard
        commands never get the contained-storage exception.
        """
        while True:
            with self._robot_dispatch_lock:
                if self._rig_safety_fault is not None:
                    raise self._rig_safety_fault
                if self._watchdog_held():
                    if self._execution_shutdown_requested.is_set():
                        raise asyncio.CancelledError(
                            "Intentional task shutdown requested"
                        )
                    trial = self._watchdog_trial
                    if (
                        trajectory_group is not None
                        and not trial.closed
                        and trial.restart_blocked is None
                        and any(
                            self._watchdog_can_finish_storage(trial, context)
                            and context._manipulator.group_name
                            == trajectory_group
                            for context in self._manipulation_contexts.values()
                        )
                    ):
                        yield
                        return
                    raise WatchdogDispatchHeldError(
                        "Watchdog trial hold; dispatch blocked",
                        group_name=trajectory_group or "both",
                    )
                failure, enabled = self._sensor_deadline.dispatch_status()
                if failure is None:
                    if self._execution_shutdown_requested.is_set():
                        raise asyncio.CancelledError(
                            "Intentional task shutdown requested"
                        )
                    if not enabled:
                        raise RigSafetyError(
                            "Robot dispatch inhibited until startup handoff"
                        )
                    yield
                    return
            fault = self._handle_sensor_gap(failure)
            if fault is not None:
                raise fault
            # Re-enter under the lock with the newly latched hold, or with a
            # fresh stream if this was an older notification.

    def _watchdog_held(self):
        trial = getattr(self, "_watchdog_trial", None)
        return trial is not None and trial.held

    def arm_watchdog_trial(self):
        if self.param("simulate") or len(self._manipulation_contexts) != 2:
            raise RuntimeError(
                "Watchdog trial requires the supervised dual-arm real rig"
            )
        self._trial_joint_subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self._watchdog_joint_sample,
            QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        with self._robot_dispatch_lock:
            self._sensor_deadline.use_trial_deadline(TRIAL_DEADLINE)
            self._watchdog_trial = WatchdogTrial()
        self.log(
            "EXPERIMENTAL watchdog: 300 ms, supervised recovery enabled",
            severity="WARN",
        )

    @contextmanager
    def watchdog_step(self, context, step):
        with self._robot_dispatch_lock:
            trial = self._watchdog_trial
            if trial.held:
                raise WatchdogDispatchHeldError(
                    "Watchdog trial hold; step not started", group_name="both"
                )
            previous_step = trial.steps.get(context)
            trial.steps[context] = step
            snapshot = (trial.evidence, trial.measured_start)
        try:
            yield snapshot
        finally:
            with self._robot_dispatch_lock:
                if previous_step is None:
                    trial.steps.pop(context, None)
                else:
                    trial.steps[context] = previous_step

    async def wait_watchdog_hold(self):
        while self._watchdog_held():
            self.raise_if_rig_safety_faulted()
            if self._execution_shutdown_requested.is_set():
                raise asyncio.CancelledError("Operator stopped watchdog trial")
            await asyncio.sleep(0.02)
        self.raise_if_rig_safety_faulted()

    @asynccontextmanager
    async def watchdog_storage_motion(self, group_name: str):
        trial = getattr(self, "_watchdog_trial", None)
        if trial is None:
            yield
            return
        while True:
            await self.wait_watchdog_hold()
            with self._robot_dispatch_lock:
                if trial.closed or self._execution_shutdown_requested.is_set():
                    raise asyncio.CancelledError(
                        "Operator stopped watchdog trial"
                    )
                if trial.held:
                    continue
                if group_name in trial.storage_groups:
                    raise RuntimeError(
                        f"Overlapping contained storage scopes for {group_name}"
                    )
                trial.storage_groups.add(group_name)
                break
        try:
            yield
        finally:
            with self._robot_dispatch_lock:
                trial.storage_groups.remove(group_name)

    def _watchdog_joint_sample(self, msg):
        trial = self._watchdog_trial
        evidence = trial.evidence if trial is not None and trial.held else None
        if evidence is None:
            return
        stamp = msg.header.stamp
        source = stamp.sec + stamp.nanosec * 1e-9
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        indices = {name: i for i, name in enumerate(msg.name)}
        for side in ("left", "right"):
            # Some joint_state broadcasters publish separate messages per arm.
            names = tuple(f"{side}_{suffix}" for suffix in JOINTS)
            if not any(name in indices for name in names):
                continue
            try:
                idx = tuple(indices[name] for name in names)
                pos = tuple(msg.position[i] for i in idx)
                vel = tuple(msg.velocity[i] for i in idx)
            except (KeyError, IndexError):
                pos, vel = (), ()
            evidence.joint(side, source, now, ros_now, pos, vel)

    @staticmethod
    def _watchdog_can_finish_storage(trial, context):
        return (
            context._manipulator.group_name in trial.storage_groups
            and not context.presentation_safety_required
        )

    def _handle_sensor_gap(self, failure):
        with self._robot_dispatch_lock:
            trial = getattr(self, "_watchdog_trial", None)
            if self._rig_safety_fault is not None:
                return self._rig_safety_fault
            if trial is not None and trial.held:
                return None
            if (
                trial is not None
                and self._sensor_deadline.failure() is not failure
            ):
                # A delayed callback can carry an old latch across handoff,
                # even when the next outage already formatted the same text.
                return None
            paused = None
            if (
                trial is not None
                and not trial.closed
                and not self._execution_shutdown_requested.is_set()
            ):
                snapshots = tuple(
                    (
                        context,
                        context.presentation_safety_required,
                        *context._manipulator.watchdog_goal_snapshot(),
                    )
                    for context in self._manipulation_contexts.values()
                )
                paused = []
                unsupported = []
                for context, in_presentation, active, handle in snapshots:
                    if not active or self._watchdog_can_finish_storage(
                        trial, context
                    ):
                        continue
                    paused.append((context, handle))
                    step = trial.steps.get(context)
                    restartable = step == FIXED_TARGET_MOVE or step in (
                        PRESENTATION_STEPS
                        if in_presentation
                        else OBJECT_RESET_STEPS
                    )
                    if handle is None or not restartable:
                        group = context._manipulator.group_name
                        goal_note = (
                            " (unconfirmed goal)" if handle is None else ""
                        )
                        unsupported.append(
                            f"{group}: {step or 'unknown step'}{goal_note}"
                        )
                trial.restart_blocked = "; ".join(unsupported) or None
                self._begin_watchdog_hold(trial)
        if paused is None:
            return self._latch_sensor_failure(failure)
        groups = ", ".join(
            context._manipulator.group_name for context, _ in paused
        )
        self.log(
            f"Watchdog trial paused groups: {groups or 'none'}; {failure}",
            severity="WARN",
        )
        if trial.restart_blocked is not None:
            self._stop_watchdog_motion(self._manipulation_contexts.values())
        elif errors := self._stop_watchdog_motion(
            context for context, _ in paused
        ):
            with self._robot_dispatch_lock:
                trial.restart_blocked = "; ".join(errors)
            self._stop_watchdog_motion(self._manipulation_contexts.values())
        self._rig_safety_loop.call_soon_threadsafe(
            self._start_watchdog_recovery, paused
        )
        return None

    @staticmethod
    def _begin_watchdog_hold(trial):
        trial.evidence = StandstillEvidence()
        trial.measured_start = None
        trial.hold_id += 1
        trial.hold_breaks = 0
        trial.hold_laser_broken = None
        trial.held = True

    def _stop_watchdog_motion(self, contexts):
        errors = []
        for context in contexts:
            for stop in (
                context._manipulator.stop_execution,
                functools.partial(context._ur.stop_program, force=True),
            ):
                try:
                    stop()
                except Exception as exc:
                    error = f"{context._manipulator.group_name}: watchdog stop request failed: {exc}"
                    errors.append(error)
                    self.log(error, severity="ERROR")
        return errors

    def _report_watchdog_restart_blocked(self):
        trial = self._watchdog_trial
        self.log(
            f"Watchdog trial: restart blocked; recording remains open: {trial.restart_blocked}",
            severity="ERROR",
        )
        self.publish_task_detail(
            "watchdog_restart_blocked",
            hold_id=trial.hold_id,
            active_attempts=trial.interrupted_trials,
            received_laser_breaks=trial.hold_breaks,
            error=trial.restart_blocked,
        )

    def _block_watchdog_restart(self, reason):
        with self._robot_dispatch_lock:
            trial = self._watchdog_trial
            if trial.restart_blocked is not None or trial.closed:
                return
            trial.restart_blocked = reason
            if not trial.held:
                self._begin_watchdog_hold(trial)
        self._stop_watchdog_motion(self._manipulation_contexts.values())
        self._report_watchdog_restart_blocked()

    async def _wait_watchdog_operator_stop(self, reason):
        self._block_watchdog_restart(reason)
        await self.wait_watchdog_hold()
        raise asyncio.CancelledError("Stopped during watchdog hold")

    def _start_watchdog_recovery(self, paused):
        trial = self._watchdog_trial
        if not trial.closed:
            trial.interrupted_trials = list(
                self._active_trial_details.copy().values()
            )
            self.publish_task_detail(
                "watchdog_hold",
                hold_id=trial.hold_id,
                paused_groups=[
                    context._manipulator.group_name for context, _ in paused
                ],
                active_attempts=trial.interrupted_trials,
            )
            if trial.restart_blocked is None:
                trial.job = asyncio.create_task(
                    self._recover_watchdog_hold(paused)
                )
            else:
                self._report_watchdog_restart_blocked()

    async def _ensure_watchdog_sync(self) -> None:
        """Confirm reference TTL is advancing while motion is still held."""
        now = self.get_clock().now().nanoseconds
        last = self._last_sync_on_ns
        if last and 0 <= now - last < 1_500_000_000:
            return
        self.publish_task_detail(
            "watchdog_sync_gap", hold_id=self._watchdog_trial.hold_id
        )
        await self.set_sync_pulses(enable=True)
        enabled_at = self.get_clock().now().nanoseconds
        async with asyncio.timeout(3.5):
            while self._last_sync_on_ns <= enabled_at:
                self.raise_if_rig_safety_faulted()
                if self._execution_shutdown_requested.is_set():
                    return
                await asyncio.sleep(0.02)
        self.publish_task_detail(
            "watchdog_sync_restored", hold_id=self._watchdog_trial.hold_id
        )

    def _check_watchdog_replay(self):
        if (
            self._rig_safety_fault is not None
            or self._execution_shutdown_requested.is_set()
            or not self._watchdog_held()
            or self._watchdog_trial.closed
            or self._watchdog_trial.restart_blocked is not None
            or not self._teensy.safe_to_execute
            or not self._watchdog_trial.evidence.ready(
                time.monotonic(), self.get_clock().now().nanoseconds * 1e-9
            )
        ):
            raise RigSafetyError(
                "Watchdog trial recovery evidence no longer valid"
            )

    @contextmanager
    def _guard_watchdog_play(self):
        # Only passed to UR watchdog_play, never to goals or other services.
        with self._robot_dispatch_lock:
            self._check_watchdog_replay()
            yield

    async def _recover_watchdog_hold(self, paused):
        trial = self._watchdog_trial
        evidence = trial.evidence
        arms = tuple(context._ur for context, _ in paused)
        try:
            async with asyncio.timeout(MAX_HOLD):
                while True:
                    self.raise_if_rig_safety_faulted()
                    if self._execution_shutdown_requested.is_set():
                        return
                    # Once the grandfathered storage scopes end, no fresh
                    # ordinary trajectory can be submitted before release.
                    with self._robot_dispatch_lock:
                        storage_pending = bool(trial.storage_groups)
                    if (
                        not storage_pending
                        and all(
                            handle.status
                            in (
                                GoalStatus.STATUS_CANCELED,
                                GoalStatus.STATUS_SUCCEEDED,
                            )
                            for _, handle in paused
                        )
                        and all(
                            await asyncio.gather(
                                *(
                                    arm.watchdog_confirm_stopped()
                                    for arm in arms
                                )
                            )
                        )
                    ):
                        if evidence.begin_clear(
                            time.monotonic(),
                            self.get_clock().now().nanoseconds * 1e-9,
                        ):
                            break
                    await asyncio.sleep(0.05)
                self.log(
                    "Watchdog trial: both arms stationary; waiting for one fresh clear second",
                    severity="WARN",
                )
                while not evidence.ready(
                    time.monotonic(), self.get_clock().now().nanoseconds * 1e-9
                ):
                    self.raise_if_rig_safety_faulted()
                    if self._execution_shutdown_requested.is_set():
                        return
                    await asyncio.sleep(0.02)
                if not all(
                    await asyncio.gather(
                        *(arm.watchdog_confirm_stopped() for arm in arms)
                    )
                ):
                    raise RigSafetyError(
                        "Watchdog trial: program no longer confirmed stopped"
                    )
                await self._ensure_watchdog_sync()
                if self._execution_shutdown_requested.is_set():
                    return
                self._check_watchdog_replay()
                # Serialize replay requests. A changed reading prevents any
                # remaining request, and any replay failure stops BOTH arms.
                async with asyncio.timeout(5.0):
                    for arm in arms:
                        await arm.watchdog_play(self._guard_watchdog_play)
                    while not all(
                        await asyncio.gather(*(arm.is_ready() for arm in arms))
                    ):
                        self.raise_if_rig_safety_faulted()
                        await asyncio.sleep(0.05)
                measured = evidence.stopped_positions()
                if arms:
                    await asyncio.to_thread(
                        self._validate_watchdog_plan_state, measured
                    )
                with self._robot_dispatch_lock:
                    self._check_watchdog_replay()
                    self._sensor_deadline.finish_trial_hold()
                    trial.measured_start = measured
                    trial.held = False
                self.log(
                    "Watchdog trial: handoff to fresh plan; 300 ms watchdog rearmed",
                    severity="WARN",
                )
                self.publish_task_detail(
                    "watchdog_resumed",
                    hold_id=trial.hold_id,
                    active_attempts=trial.interrupted_trials,
                    received_laser_breaks=trial.hold_breaks,
                )
        except asyncio.CancelledError:
            self.publish_task_detail(
                "watchdog_cancelled",
                hold_id=trial.hold_id,
                active_attempts=trial.interrupted_trials,
                received_laser_breaks=trial.hold_breaks,
            )
            raise
        except Exception as exc:
            self._block_watchdog_restart(
                f"watchdog trial recovery failed: {type(exc).__name__}: {exc}"
            )

    def _validate_watchdog_plan_state(self, measured):
        if len(measured) != 2 * len(JOINTS):
            raise RigSafetyError(
                "Watchdog trial missing stopped joint positions"
            )
        with self._moveit.planning_lock:
            scene_state = self._moveit.get_current_state()
            validate_stopped_positions(measured, scene_state.joint_positions)

    def _get_rig_safety_fault(self) -> RigSafetyError | None:
        # Also check on the submitting thread: a command between periodic
        # watchdog checks must not use the last apparently clear reading.
        if not self._watchdog_held() and (
            failure := self._sensor_deadline.failure()
        ):
            return self._handle_sensor_gap(failure)
        with self._rig_safety_fault_lock:
            return self._rig_safety_fault

    def _watch_sensor_stream(self) -> None:
        # Independent of incoming ROS messages, ROS time, and the experiment
        # event loop (which can be occupied by planning).
        while (failure := self._sensor_deadline.watch()) is not None:
            if self._handle_sensor_gap(failure) is not None:
                return
            self._sensor_deadline.wait_for_trial_rearm(failure)

    def _start_sensor_watchdog(self):
        self._sensor_watchdog_thread = threading.Thread(
            target=self._watch_sensor_stream,
            name="teensy-safety-watchdog",
            daemon=True,
        )
        self._sensor_watchdog_thread.start()

    def _latch_sensor_failure(self, failure: str) -> RigSafetyError:
        # Stream deadline arms before startup dashboard recovery. UR safety
        # mode changes during that recovery retain their separate arming rule.
        return self._latch_rig_safety_fault(
            RigSafetyError(f"Teensy safety stream failure: {failure}"),
            stream_armed=True,
        )

    def _latch_rig_safety_fault(
        self, fault: RigSafetyError, *, stream_armed: bool = False
    ) -> RigSafetyError:
        """Latch one fatal fault and immediately stop both robot programs."""
        with self._robot_dispatch_lock, self._rig_safety_fault_lock:
            if self._rig_safety_fault is not None:
                return self._rig_safety_fault
            if not self._rig_safety_monitor_armed and not stream_armed:
                return fault
            self._rig_safety_fault = fault
            loop = self._rig_safety_loop
            event = self._rig_safety_event

        self.log(
            f"FATAL RIG SAFETY FAULT: {fault}. Automatic recovery is "
            "disabled for this session; inspect the robots and restart "
            "Commander explicitly.",
            severity="ERROR",
        )
        # A failed stop request on one arm must not skip the other arm,
        # remaining stop channels, or cancellation of the task.
        for name, context in self._manipulation_contexts.items():
            stops = [context._manipulator.stop_execution]
            if not self.param("simulate"):
                stops.append(
                    functools.partial(context._ur.stop_program, force=True)
                )
            for stop in stops:
                try:
                    stop()
                except Exception as error:
                    self.log(
                        f"Stop request failed for {name}: {error!r}",
                        severity="ERROR",
                    )

        if loop is not None and event is not None:
            loop.call_soon_threadsafe(event.set)
        return fault

    def stop_all_execution(self) -> None:
        """Immediately cancel active trajectory goals for both arms.

        This is deliberately synchronous and safe to call repeatedly so signal
        and safety paths can stop motion before awaiting coroutine cleanup.
        """
        for context in self._manipulation_contexts.values():
            context._manipulator.stop_execution()

    def bind_operator_stop_future(
        self, cancel_future: concurrent.futures.Future
    ) -> None:
        """Bind the process-level task cancellation signal used by Ctrl-C."""
        with self._operator_stop_lock:
            self._operator_stop_future = cancel_future

    def request_execution_shutdown(self) -> None:
        """Latch intentional shutdown before immediately canceling both arms.

        Safety fault handlers keep using stop_all_execution() directly: they
        must never be reclassified as an operator-requested cancellation.
        """
        with self._robot_dispatch_lock:
            self._execution_shutdown_requested.set()
            holding = self._watchdog_held()
        self.stop_all_execution()
        if holding:
            for context in self._manipulation_contexts.values():
                try:
                    context._ur.stop_program(force=True)
                except Exception as exc:
                    self.log(
                        f"Watchdog operator stop failed: {exc}",
                        severity="ERROR",
                    )

    def _operator_stop_callback(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Cancel both arms and the active task from the operator dashboard."""
        self.log(
            "Operator stop requested from session dashboard",
            severity="WARN",
        )
        # Mark intent before canceling goals; coroutine cancellation may arrive
        # after a controller's expected ExecutionStoppedError.
        self.request_execution_shutdown()
        with self._operator_stop_lock:
            cancel_future = self._operator_stop_future
            if cancel_future is None:
                response.success = False
                response.message = "Commander stop pathway is not ready"
                return response
            if cancel_future.done():
                response.success = True
                response.message = "Task is already stopping"
                return response
            cancel_future.set_result("operator stop")
        response.success = True
        response.message = "Stopping task and both robot trajectories"
        return response

    def _handle_rig_execution_fault(
        self, robot_name: str, error: ExecutionError
    ) -> RigSafetyError:
        """Make a real trajectory execution failure fatal rig-wide."""
        return self._latch_rig_safety_fault(
            RigExecutionSafetyError(robot_name, error)
        )

    def _handle_rig_state_collision_fault(
        self, robot_name: str, error: BaseException
    ) -> RigSafetyError:
        """Make a planner-reported start-state collision fatal rig-wide."""
        return self._latch_rig_safety_fault(
            RobotStateCollisionError(
                [robot_name], phase="motion planning", cause=error
            )
        )

    @contextmanager
    def _allow_right_wall_for_start_check(
        self, attached_object_id: str | None
    ):
        """Temporarily allow the right arm through its virtual wall only."""
        right = self._manipulation_contexts["right_manipulator"]._manipulator
        ids = list(right.param("presentation_region.robot_collision_ids"))
        if attached_object_id is not None:
            ids.append(attached_object_id)
        with self._moveit.planning_scene_write():
            modified = self._moveit.allow_collision(
                ids, "right_presentation_wall"
            )
            try:
                yield
            finally:
                if modified:
                    self._moveit.disallow_collision(*zip(*modified))

    @ensure_context
    def validate_task_start_state(
        self,
        *,
        allow_right_presentation_wall: bool = False,
        attached_object_id: str | None = None,
    ) -> None:
        """Refuse task execution if either arm starts in collision.

        Smooth pursuit may allow overlap with the right virtual presentation
        wall, including for its modeled fixture when known. All other checks
        still run for both arms. This method never moves either arm.
        """
        current_state = self._moveit.get_current_state()

        def find_invalid_robots() -> list[str]:
            return [
                robot_name
                for robot_name, context in self._manipulation_contexts.items()
                if not self._moveit.is_state_valid(
                    current_state,
                    context._manipulator.group_name,
                    verbose=True,
                )
            ]

        if allow_right_presentation_wall:
            with self._allow_right_wall_for_start_check(attached_object_id):
                invalid_robots = find_invalid_robots()
        else:
            invalid_robots = find_invalid_robots()
        if not invalid_robots:
            self.log("Task startup robot-state collision check passed")
            return

        fault = RobotStateCollisionError(
            invalid_robots,
            phase="task startup preflight",
        )
        raise self._latch_rig_safety_fault(fault)

    @property
    def rig_safety_faulted(self) -> bool:
        """Whether this Commander session has latched a fatal rig fault."""
        return self._get_rig_safety_fault() is not None

    def raise_if_rig_safety_faulted(self) -> None:
        """Raise the latched fatal rig safety error, if present."""
        fault = self._get_rig_safety_fault()
        if fault is not None:
            raise fault

    async def wait_for_rig_safety_fault(self) -> None:
        """Wait until either arm reports a fatal safety fault, then raise it."""
        event = self._rig_safety_event
        if event is None:
            raise RuntimeError("Commander safety monitor is not active")
        self.raise_if_rig_safety_faulted()
        await event.wait()
        self.raise_if_rig_safety_faulted()
        raise RuntimeError("Safety fault event set without a latched fault")

    def _ur_safety_mode_callback(
        self, robot_name: str, msg: SafetyMode
    ) -> None:
        """Latch UR stop/fault modes and immediately stop both manipulators."""
        mode_name = _FATAL_UR_SAFETY_MODES.get(msg.mode)
        if mode_name is None:
            return

        self._latch_rig_safety_fault(
            URSafetyViolationError(robot_name, mode_name)
        )

    def _teensy_sensor_callback(self, msg: TeensySensor) -> None:
        """Handle Teensy sensor updates for safety monitoring.

        Immediately stops robot execution if safety conditions are
        violated (e.g., safety laser broken while robot is moving).

        Args:
            msg: Current sensor state from the Teensy.
        """
        stamp = msg.header.stamp
        source = stamp.sec * 1_000_000_000 + stamp.nanosec
        if failure := self._sensor_deadline.received(
            source,
            not msg.is_safety_laser_broken,
        ):
            if self._handle_sensor_gap(failure) is not None:
                return
        last_pulse = msg.sync_pulse_last_time_on
        self._last_sync_on_ns = (
            last_pulse.sec * 1_000_000_000 + last_pulse.nanosec
        )
        if self._watchdog_held():
            trial = self._watchdog_trial
            broken = bool(msg.is_safety_laser_broken)
            if broken and trial.hold_laser_broken is False:
                trial.hold_breaks += 1
            trial.hold_laser_broken = broken
            trial.evidence.reading(
                source * 1e-9,
                time.monotonic(),
                self.get_clock().now().nanoseconds * 1e-9,
                not msg.is_safety_laser_broken,
            )
            return
        # Record raw beam edges for every arm before deciding whether an
        # active trajectory needs to be stopped. This preserves breaks that
        # occur while a UR program is being restored and no trajectory is
        # currently marked executing.
        for context in self._manipulation_contexts.values():
            context.observe_laser_state(bool(msg.is_safety_laser_broken))

        if not self._teensy.safe_to_execute:
            for robot_name, context in self._manipulation_contexts.items():
                if (
                    context._manipulator.executing
                    and context.presentation_safety_required
                ):
                    if context.request_laser_safety_stop():
                        self.log(
                            f"Not safe to execute for {robot_name}, "
                            "stopping UR program once",
                            severity="WARN",
                        )

    def _safe_to_execute_condition(self) -> bool:
        return not self.rig_safety_faulted and (
            not any(
                x.presentation_safety_required
                for x in self._manipulation_contexts.values()
            )
            or self._teensy.safe_to_execute
        )

    ###########################################################################
    ########## User Interface #################################################
    ###########################################################################

    @ensure_context
    async def set_sync_pulses(
        self, enable: bool, duration: Optional[int | float] = None
    ) -> None:
        """Control the experiment sync-pulse generator without moving robots."""
        await self._teensy.set_sync_pulses(enable=enable, duration=duration)

    @ensure_context
    async def wait_for_eyelink_recorder(self, timeout: float = 10.0) -> None:
        """Require the real rosbag recorder to be attached to EyeLink data."""
        await self._eyelink.wait_for_recorder_subscription(timeout=timeout)

    @ensure_context
    async def play_sound(
        self,
        note: Optional[Note | Mapping[str, Any]] = None,
        duration: Optional[float] = None,
    ):
        """Play a note for a given duration.

        Args:
            note: Note to play. If None, the default note is used.
            duration: Duration of the sound in seconds. If None, the default duration is used.
        """
        await self._sound.play(note, duration)

    @ensure_context
    async def pulse_buzzer(
        self, arm: Literal["left", "right", "both"] = "both"
    ) -> None:
        """Pulse the selected hand buzzer(s) for one second."""
        await self._teensy.pulse_buzzer(arm)

    @ensure_context
    async def release_arm(self, arm: Literal["left", "right", "both"]) -> None:
        """Release the specified arm lock(s).

        Args:
            arm: Which arm(s) to release - "left", "right", or "both".
        """
        await self._teensy.set_arm_lock(arm, lock=False)

    @ensure_context
    async def lock_arm(self, arm: Literal["left", "right", "both"]) -> None:
        """Lock the specified arm lock(s).

        Args:
            arm: Which arm(s) to lock - "left", "right", or "both".
        """
        await self._teensy.set_arm_lock(arm, lock=True)

    @ensure_context
    async def lock_arms_and_wait(
        self, timeout: Optional[float] = None
    ) -> bool:
        """Lock arms and wait for safety conditions to be met.

        Engages both arm lock solenoids and waits for the subject to
        place their arms in the locks and for the safety laser to
        be unbroken.

        Args:
            timeout: Maximum wait time in seconds, or None for default.

        Returns:
            True if safety conditions met within timeout.
        """
        return await self._teensy.lock_arms_and_wait(
            timeout, condition=self._safe_to_execute_condition
        )

    @ensure_context
    async def reveal_smartglass(self) -> None:
        """Make the smartglass transparent (subject can see through)."""
        await self._teensy.set_smartglass(reveal=True)

    @ensure_context
    async def occlude_smartglass(self) -> None:
        """Make the smartglass opaque (subject's view is blocked)."""
        await self._teensy.set_smartglass(reveal=False)

    @ensure_context
    async def stop_reward(self) -> None:
        """Stop any active reward delivery immediately."""
        await self._teensy.set_reward(activate=False)

    @ensure_context
    async def start_reward_and_wait(self, duration: float) -> None:
        """Deliver reward for the specified duration.

        Args:
            duration: Reward duration in seconds.
        """
        await self._teensy.start_reward_and_wait(duration)

    @ensure_context
    async def flic_response_time(
        self, object_id: str, *, timeout: Optional[float] = None
    ) -> float | None:
        """Measure response time using the Flic button.

        Waits for the subject to press the Flic button associated with
        the currently attached object and returns the ROS timestamp
        (converted to seconds) that the button was pressed.

        Args:
            timeout: Maximum wait time in seconds, or None for no timeout.

        Returns:
            ROS timestamp (converted to seconds) that button was pressed
            or None if the timeout was reached before a press.
        """
        bd_addr = self.param(f"flic.bd_addrs.{object_id}")

        return await self._flic.response_time(bd_addr, timeout)

    @ensure_context
    async def smooth_pursuit_and_reward(self) -> None:
        """Monitor smooth pursuit and provide contingent reward.

        Continuously monitors the subject's eye movements. When smooth
        pursuit is detected, plays a tone and accumulates reward credit.
        Periodically delivers reward if the pursuit ratio exceeds the
        threshold.

        Runs until cancelled externally.
        """
        interval_start_time: float | None = None
        last_smooth_pursuit = False
        pursuit_count = 0
        count = 0

        async def callback(smooth_pursuit: bool):
            """Consumer for the eyelink smooth pursuit queue."""
            nonlocal interval_start_time
            nonlocal count
            nonlocal pursuit_count
            nonlocal last_smooth_pursuit

            duration = self.param("smooth_pursuit.reward_duration")
            interval = self.param("smooth_pursuit.reward_interval")
            reward_threshold = self.param(
                "smooth_pursuit.reward_threshold_ratio"
            )

            count += 1
            if smooth_pursuit:
                pursuit_count += 1
                if not last_smooth_pursuit:
                    self.log("Smooth pursuit started", severity="INFO")
                    self._sound.start_note()
            elif last_smooth_pursuit:
                self.log("Smooth pursuit ended", severity="INFO")
                self._sound.stop_note()

            if interval_start_time is None:
                interval_start_time = self.ros_time()
            elif self.ros_time() - interval_start_time >= interval:
                if pursuit_count / count >= reward_threshold:
                    await self._teensy.set_reward(
                        activate=True, duration=duration
                    )

                interval_start_time = self.ros_time()
                pursuit_count = 0
                count = 0

            last_smooth_pursuit = smooth_pursuit

        try:
            await self._eyelink.smooth_pursuit(callback)
        finally:
            self._sound.stop_everything()
            try:
                await self._teensy.set_reward(activate=False)
            except Exception as e:
                self.log(f"Error stopping reward: {e}", severity="ERROR")

    @property
    @ensure_context
    def robot_names(self) -> list[str]:
        """Get list of available robot names.

        Returns:
            List of configured robot identifiers.
        """
        return list(self._manipulation_contexts.keys())

    @ensure_context
    def reachable_object_ids(self, robot_name: str) -> set[str]:
        """Get the IDs of reachable objects for a robot.

        Args:
            robot_name: Name of the robot.

        Returns:
            Set of object IDs this robot can manipulate.

        Raises:
            ValueError: If robot_name is not configured.
        """
        if robot_name not in self.robot_names:
            raise ValueError(
                f"Unsupported robot_name: {robot_name}. "
                f"Available: {self.robot_names}"
            )
        return self._manipulation_contexts[
            robot_name
        ]._manipulator.reachable_object_ids

    @ensure_context
    def manipulation_context(
        self, robot_name: str
    ) -> ManipulationContextManager:
        """Get the manipulation context for a specific robot.

        Args:
            robot_name: Name of the robot.

        Returns:
            ManipulationContextManager for the robot.

        Raises:
            ValueError: If robot_name is not configured.
        """
        if robot_name not in self.robot_names:
            raise ValueError(
                f"Unsupported robot_name: {robot_name}. "
                f"Available: {self.robot_names}"
            )
        return self._manipulation_contexts[robot_name]

    @asynccontextmanager
    async def presentation_manipulation_context(self, robot_name: str):
        """Keep the laser gate active even before the arm has moved."""
        context = self.manipulation_context(robot_name)
        previous = context._force_presentation_safety
        context._force_presentation_safety = True
        try:
            async with context as manipulator:
                yield manipulator
        finally:
            context._force_presentation_safety = previous

    @ensure_context
    async def manipulation_preflight(
        self, *, num_seeds: int = 32
    ) -> dict[str, Any]:
        """Plan-only validation of manipulation branches for every mount.

        The implementation refuses to run unless Commander is in mock mode.
        """
        from tabletop_rig.manipulation_preflight import run_preflight

        return await run_preflight(self, num_seeds=num_seeds)

    @ensure_context
    def apply_manipulation_preflight(
        self,
        *,
        report_name: str = "manipulation_preflight.yaml",
        allow_real_use: bool = False,
    ) -> dict[str, Any]:
        """Apply mock branches in simulation and report compatible objects."""
        from tabletop_rig.manipulation_preflight import load_compatible_results

        results = load_compatible_results(
            self,
            report_name=report_name,
            allow_real_use=allow_real_use,
        )
        for context in self._manipulation_contexts.values():
            manipulator = context._manipulator
            manipulator._set_preflight_pre_fetch_branches(
                results["branches_by_group"].get(manipulator.group_name, {})
            )
        self.log(
            f"Applied manipulation preflight {report_name}: "
            f"{len(results['available_object_ids'])} PASS, "
            f"{len(results['unavailable_object_ids'])} UNAVAILABLE, "
            f"{len(results['stale_object_ids'])} stale/missing, "
            f"mode={'mock' if self.param('simulate') else 'real'}"
        )
        return results

    async def __aenter__(self) -> Self:
        """Enter the async context manager.

        Start the sensor watchdog. For the task runner, defer controller
        recovery until its explicitly motion-inhibited preflight is finished.

        Returns:
            The Commander instance.
        """
        self.log("Entering commander context manager")

        if self._entered_context:
            raise RuntimeError("Commander context manager already entered")

        if self._exited_context:
            raise RuntimeError("Commander context manager already exited")

        self._rig_safety_loop = asyncio.get_running_loop()
        self._rig_safety_event = asyncio.Event()

        # DDS discovery may precede the first sample. Never enable dashboard
        # recovery or a task based on a default-constructed sensor message.
        try:
            loop = asyncio.get_running_loop()
            startup_deadline = loop.time() + max(
                1.0, self._sensor_deadline.timeout
            )
            while (
                not self._sensor_deadline.fresh()
                and loop.time() < startup_deadline
            ):
                self.raise_if_rig_safety_faulted()
                await asyncio.sleep(0.01)
            self._sensor_deadline.arm(inhibited=self._defer_startup_recovery)
            self.raise_if_rig_safety_faulted()
            self._start_sensor_watchdog()
            await self._teensy.set_sync_pulses(enable=False)
            if self._defer_startup_recovery:
                self.log(
                    "Task preflight: robot dispatch inhibited; "
                    f"sensor deadline {INHIBITED_STARTUP_SECONDS:.3f}s"
                )
            else:
                await self._recover_startup_controllers()
            self.raise_if_rig_safety_faulted()
        except BaseException:
            await self.__aexit__(None, None, None)
            raise
        with self._rig_safety_fault_lock:
            self._rig_safety_monitor_armed = True
        self._entered_context = True
        return self

    async def _recover_startup_controllers(self) -> None:
        async def recover():
            async with asyncio.TaskGroup() as tg:
                tg.create_task(
                    self._teensy.set_sync_pulse_solenoid(activate=True)
                )
                for context in self._manipulation_contexts.values():
                    tg.create_task(context._ur.reset())

        await _wait_for_task_or_safety_fault(
            self, asyncio.create_task(recover())
        )

    async def finish_task_preflight(self) -> None:
        """Release a prepared task only on a new safe sample, never by timeout."""
        self.raise_if_rig_safety_faulted()
        if not self._defer_startup_recovery:
            return  # A direct caller already entered a strictly monitored context.
        after_ns = self.get_clock().now().nanoseconds
        after_seq = self._sensor_deadline.receipt_sequence()
        loop = asyncio.get_running_loop()
        deadline = loop.time() + INHIBITED_STARTUP_SECONDS
        while loop.time() < deadline:
            self.raise_if_rig_safety_faulted()
            if self._execution_shutdown_requested.is_set():
                raise asyncio.CancelledError(
                    "Operator stopped task during preflight"
                )
            if self._teensy.safe_to_execute and self._sensor_deadline.promote(
                after_seq, after_ns, self.get_clock().now().nanoseconds
            ):
                break
            await asyncio.sleep(0.005)
        else:
            self.raise_if_rig_safety_faulted()
            raise self._latch_sensor_failure(
                "no fresh clear post-preflight sample within "
                f"{INHIBITED_STARTUP_SECONDS:.3f}s"
            )
        self._defer_startup_recovery = False
        self.log(
            "Fresh post-preflight safety sample; motion deadline "
            f"{self._sensor_deadline.timeout:.3f}s before controller recovery"
        )
        await self._recover_startup_controllers()
        self.raise_if_rig_safety_faulted()

    async def __aexit__(
        self,
        exc_type: Optional[type[BaseException]],
        exc_value: Optional[BaseException],
        exc_tb: Optional[TracebackType],
    ) -> bool | None:
        """Exit the async context manager.

        Handles recoverable errors by resetting the commander.
        Always cleans up MoveIt resources.

        Args:
            exc_type: Exception type if an exception occurred.
            exc_value: Exception instance if an exception occurred.
            exc_tb: Traceback if an exception occurred.

        Returns:
            True if a recoverable error was handled, False otherwise.
        """
        self.log("Exiting commander context manager")
        trial = getattr(self, "_watchdog_trial", None)
        if trial is not None:
            trial.closed = True
        if (
            trial is not None
            and trial.job is not None
            and not trial.job.done()
        ):
            trial.job.cancel()
            await asyncio.gather(trial.job, return_exceptions=True)
        self._sensor_deadline.disarm()
        if self._sensor_watchdog_thread is not None:
            self._sensor_watchdog_thread.join()
        with self._rig_safety_fault_lock:
            self._rig_safety_monitor_armed = False
        try:
            await self._teensy.set_sync_pulses(enable=False)
        except BaseException as e:
            self.log(f"Failed to disable sync pulses: {e!r}")

        try:
            await self._teensy.set_sync_pulse_solenoid(activate=False)
        except BaseException as e:
            self.log(f"Failed to set sync pulse solenoid: {e!r}")

        try:
            self.destroy_node()
        except BaseException as e:
            self.log(f"Failed to destroy node: {e!r}")

        self._entered_context = False
        self._exited_context = True


async def _wait_for_task_or_safety_fault(
    commander: Commander, task: asyncio.Task
) -> None:
    """Run a Commander coroutine until it finishes or a rig fault occurs."""
    safety_task = asyncio.create_task(commander.wait_for_rig_safety_fault())
    try:
        done, _ = await asyncio.wait(
            (task, safety_task), return_when=asyncio.FIRST_COMPLETED
        )
        if safety_task in done:
            if not task.done():
                task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
            finally:
                # A separate cleanup error must not hide the fatal diagnosis.
                await safety_task

        safety_task.cancel()
        try:
            await safety_task
        except asyncio.CancelledError:
            pass
        await task
        commander.raise_if_rig_safety_faulted()
    except asyncio.CancelledError:
        # Stop controller goals before allowing task cancellation cleanup to
        # run. Awaiting the task here keeps that cleanup inside the live
        # Commander context and prevents asyncio.run() from discovering an
        # orphan task during shutdown.
        commander.request_execution_shutdown()
        if not task.done():
            task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        raise
    finally:
        if not safety_task.done():
            safety_task.cancel()


async def debug_commander(
    commander: Commander, config: Optional[str] = None
) -> None:
    """Run the commander interactively for debugging.

    Sets a breakpoint and runs an infinite loop for
    interactive debugging via attached debugger.

    Args:
        commander: The Commander instance.
        config: Unused configuration path.
    """
    while True:
        # pose_stamped = commander.eef_pose_stamped()
        # old_frame_transform = commander.get_frame_transform(
        #     pose_stamped.header.frame_id
        # )
        # rel_pose = change_reference_frame_pose(
        #     old_pose=pose_stamped.pose,
        #     old_frame_transform=old_frame_transform,
        #     new_frame_transform=grid_origin_matrix,
        # )
        # position, euler = arrays_from_pose_msg(rel_pose, euler=True)
        # commander.log(
        #     f"Eef relative position: {position.round(4).tolist()}, euler: {euler.round(4).tolist()}"
        # )
        await asyncio.sleep(1)


async def asyncio_runner(
    commander: Commander,
    coro_fn: Callable[[Commander, Optional[str]], Coroutine],
    config: str | None,
    cancel_future: concurrent.futures.Future,
    max_workers: int | None,
) -> None:
    """Run an experiment coroutine with proper executor setup.

    Configures the asyncio event loop with a thread pool executor and
    runs the experiment coroutine. Handles cancellation when the ROS
    executor stops.

    Args:
        coro_fn: Async function to run (signature: commander, config).
        commander: The Commander instance.
        config: Configuration file path to pass to coro_fn.
        spin_future: Future for the ROS executor spin thread.
        max_workers: Number of thread pool workers.
    """
    tpe = concurrent.futures.ThreadPoolExecutor(max_workers=max_workers)
    loop = asyncio.get_event_loop()
    loop.set_default_executor(tpe)

    try:
        # Only a task that explicitly owns its preflight handoff can defer
        # dashboard recovery. All other entry points retain strict startup.
        if getattr(coro_fn, "inhibited_preflight", False) is True:
            commander._defer_startup_recovery = True
        async with commander:
            task = asyncio.create_task(coro_fn(commander, config))

            def stop_and_cancel() -> None:
                commander.request_execution_shutdown()
                task.cancel()

            cancel_future.add_done_callback(
                lambda _: (
                    loop.call_soon_threadsafe(stop_and_cancel)
                    if loop.is_running()
                    else None
                )
            )
            await _wait_for_task_or_safety_fault(commander, task)
    except asyncio.CancelledError:
        # Cancellation is a clean exit only in the absence of a real fault,
        # including one reported concurrently during stop/teardown.
        commander.raise_if_rig_safety_faulted()
    except BaseException as e:
        print(
            f"Caught exception in task: \n "
            f"{' '.join(traceback.format_exception(e))}"
        )
        raise


def spin_notify(executor: Executor, cancel_future: concurrent.futures.Future):
    first_exc = None
    while executor.context.ok() and not executor._is_shutdown:
        try:
            executor.spin()
            assert not executor.context.ok() or executor._is_shutdown
        except Exception as e:
            print(
                f"Caught exception in executor: \n "
                f"{' '.join(traceback.format_exception(e))}"
            )
            if first_exc is None:
                first_exc = e
        finally:
            if not cancel_future.done():
                cancel_future.set_result(None)

    if not cancel_future.done():
        cancel_future.set_result(None)

    if first_exc is not None:
        raise first_exc


EXECUTOR_TYPE = "single-threaded"


def main_sync(args=None) -> None:
    """Entry point for the commander node.

    Parses command line arguments, optionally loads a custom experiment
    coroutine, and runs the commander node.

    Args:
        args: Command line arguments (uses sys.argv if None).

    Command line options:
        --coro-module: Python module containing the experiment coroutine.
        --coro-name: Name of the coroutine function to run.
        --coro-config: Configuration file path for the experiment.
        --max-workers: Number of thread pool workers.
        --debug: Enable debugpy for remote debugging.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    executor = None
    spin_future = None

    try:
        # Parse non-ROS arguments
        parser = argparse.ArgumentParser()
        parser.add_argument("--coro-module", type=str, default=None)
        parser.add_argument("--coro-name", type=str, default=None)
        parser.add_argument("--coro-config", type=str, default=None)
        parser.add_argument("--max-workers", type=int, default=None)
        parser.add_argument("--debug", action="store_true", default=False)

        non_ros_args = rclpy.utilities.remove_ros_args(args)
        args, _ = parser.parse_known_args(non_ros_args)

        if args.coro_module is not None and args.coro_name is not None:
            print(
                f"Loading coroutine {args.coro_name} from module {args.coro_module} "
            )
            coro_fn: Callable[[Commander, Optional[str]], Coroutine] = getattr(
                importlib.import_module(args.coro_module),
                args.coro_name,
            )
        elif args.coro_name is not None or args.coro_module is not None:
            raise ValueError(
                "Both coro_module and coro_name must be provided when one is provided"
            )
        else:
            print(
                "No coroutine module or name provided, running in debug mode"
            )
            coro_fn = debug_commander
            args.coro_config = None

        if args.coro_config is not None:
            print(f"Config file: {args.coro_config}")

        if args.debug:
            import debugpy

            print("Debug mode enabled")
            debugpy.listen(1300)
            print("Waiting for debugger to attach")
            debugpy.wait_for_client()
            print("Debugger attached")

        match EXECUTOR_TYPE:
            case "events":
                executor = EventsExecutor()
            case "single-threaded":
                executor = SingleThreadedExecutor()
            case "multi-threaded":
                executor = MultiThreadedExecutor()
            case _:
                raise ValueError(f"Unsupported EXECUTOR_TYPE: {EXECUTOR_TYPE}")

        tpe = concurrent.futures.ThreadPoolExecutor(max_workers=1)
        cancel_future = concurrent.futures.Future()
        spin_future = tpe.submit(spin_notify, executor, cancel_future)

        commander = Commander()
        commander.bind_operator_stop_future(cancel_future)
        executor.add_node(commander)

        asyncio.run(
            asyncio_runner(
                commander,
                coro_fn,
                args.coro_config,
                cancel_future,
                args.max_workers,
            )
        )
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            print("Shutting down executor")
            executor.shutdown()
        if spin_future is not None:
            print("Raising executor spin errors")
            spin_future.result()
        print("Shutting down rclpy")
        rclpy.try_shutdown()  # type: ignore


def main(args=None):
    """Entry point for the flic node."""
    try:
        main_sync(args)
        # rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        # print_signal_handler()
        # asyncio.run(main_async(args), debug=True)
        # asyncio.run(main_async(args))
    except KeyboardInterrupt:
        print("Keyboard interrupt")
