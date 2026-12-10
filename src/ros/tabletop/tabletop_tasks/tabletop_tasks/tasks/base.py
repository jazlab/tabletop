"""Base task classes for behavioral experiments.

This module provides the abstract base class for all experimental tasks
in the TableTop system. Tasks orchestrate the sequence of robot actions,
subject interactions, and trial logic for behavioral experiments.

The task architecture follows a standard trial-based structure:
1. Prepare trial (fetch and position object)
2. Run trial (present stimulus, collect response)
3. Reset trial (return object to home position)

Tasks work with trial generators to produce sequences of trials,
and can be configured via YAML configuration files.

Classes:
    NullTrialGenerator: Placeholder generator that yields a single None trial.
    BaseTask: Abstract base class for all experimental tasks.

Example:
    class MyTask(BaseTask):
        async def run_trial(self, trial_spec):
            await self.commander.reveal_smartglass()
            response = await self.commander.flic_response_time()
            return TrialFeedback(reaction_time=response)
"""

import asyncio
import uuid
from abc import ABCMeta, abstractmethod
from collections.abc import Mapping
from contextvars import ContextVar
from dataclasses import dataclass
from typing import Any

from rclpy.impl.rcutils_logger import RcutilsLogger
from rpyutils.import_c_library import importlib
from tabletop_interfaces.msg import TaskEvent
from tabletop_rig import task_events
from tabletop_rig.exceptions import (
    ManipulationContextExitedError,
    PlanningError,
    StateTransitionError,
)
from tabletop_rig.nodes import Commander
from tabletop_rig.nodes.commander import ManipulationContextManager
from tabletop_rig.utils.logging import LoggerMixin

from tabletop_tasks.trial_generators.base import (
    BaseTrialGenerator,
    DefaultTrialGenerator,
    TrialFeedback,
    TrialSpec,
)


@dataclass
class _TrialAttempt:
    spec: TrialSpec
    attempt_id: str
    feedback: TrialFeedback | None = None


_active_attempt = ContextVar("_active_attempt", default=None)


def _planning_error_only(error: BaseException | None) -> bool:
    """Return True only when every recovered leaf is a planning error."""
    if isinstance(error, PlanningError):
        return True
    if isinstance(error, BaseExceptionGroup):
        return bool(error.exceptions) and all(
            _planning_error_only(child) for child in error.exceptions
        )
    return False


class BaseTask(LoggerMixin, metaclass=ABCMeta):
    """Abstract base class for all TableTop experimental tasks.

    Tasks define the logic for running behavioral experiments, including
    stimulus presentation, response collection, and reward delivery.
    Subclasses must implement run_trial() to define trial-specific logic.

    The default run() implementation provides a standard trial loop that:
    1. Locks arms and occludes smartglass for safety
    2. Prepares each trial (fetches and positions object)
    3. Runs the trial and collects feedback
    4. Resets the trial (returns object)

    Subclasses can override run() for custom experiment structures.

    Attributes:
        commander: Reference to the Commander node for robot control.
        _trial_generator: Generator producing TrialSpec objects.
        _logger: ROS logger for this task.
    """

    def __init__(
        self,
        name: str,
        commander: Commander,
        trial_generator: BaseTrialGenerator | Mapping[str, Any] | None = None,
    ):
        """Initialize the base task.

        Args:
            commander: Commander instance for robot and peripheral control.
            trial_generator: Either a BaseTrialGenerator instance, or a dict
                with "class" and "kwargs" keys for dynamic instantiation.
                If None, tasks must handle trial generation themselves.
            logger_name: Optional name for the ROS logger (currently unused).

        Raises:
            ValueError: If trial_generator dict specifies a class that isn't
                a BaseTrialGenerator subclass.
        """
        self._commander = commander

        self._logger = commander.get_logger().get_child(name)

        # Create trial_generator from config dict if necessary
        if trial_generator is None:
            self._trial_generator = DefaultTrialGenerator(commander)
        elif isinstance(trial_generator, BaseTrialGenerator):
            self._trial_generator = trial_generator
        if isinstance(trial_generator, Mapping):
            self._trial_generator: BaseTrialGenerator = getattr(
                importlib.import_module("tabletop_tasks.trial_generators"),
                trial_generator["class"],
            )(commander, **trial_generator["kwargs"])
            if not isinstance(self._trial_generator, BaseTrialGenerator):
                raise ValueError(
                    "trial_generator class must be an instance of BaseTrialGenerator"
                )

    def get_logger(self) -> RcutilsLogger:
        """Get the task logger instance.

        Returns:
            ROS logger for this task.
        """
        return self._logger

    @property
    def commander(self) -> Commander:
        """Get the commander instance.

        Returns:
            The Commander node reference for robot control.
        """
        return self._commander

    @abstractmethod
    async def run(self) -> None:
        """Run the complete task.

        Subclasses must implement this method, which is called in run.py and
        which defines the task runtime.

        Users must remember to use the Commander as an asynchronous context
        manager (`async with self.commander`) before calling any commander
        methods.
        """


class BaseObjectInteractionTask(BaseTask, metaclass=ABCMeta):
    """Base class for tasks with object manipulation trial structure.

    Implements the standard trial loop: prepare object, run trial, reset
    object. Automatically handles smartglass occlusion, arm locks, and
    the manipulation context during each trial. Runs trials asynchronously,
    allowing multiple robots to execute trials concurrently.

    Subclasses must implement run_trial() to define trial-specific logic.

    Attributes:
        commander: Reference to the Commander node for robot control.
        _trial_generator: Generator producing TrialSpec objects.
        _logger: ROS logger for this task.
        _trial_lock: Lock ensuring only one arm executes at a time.
        _trial_condition: Condition variable for trial synchronization.
    """

    _startup_pickup_stagger_s = 0.0

    def __init__(
        self,
        name: str,
        commander: Commander,
        trial_generator: BaseTrialGenerator | Mapping[str, Any] | None = None,
    ):
        """Initialize the base object interaction task.

        Args:
            name: Name for the ROS logger.
            commander: Commander instance for robot and peripheral control.
            trial_generator: Either a BaseTrialGenerator instance, or a dict
                with "class" and "kwargs" keys for dynamic instantiation.
                If None, tasks must handle trial generation themselves.

        Raises:
            ValueError: If trial_generator dict specifies a class that isn't
                a BaseTrialGenerator subclass.
        """
        self._commander = commander

        self._logger = commander.get_logger().get_child(name)

        # Create trial_generator from config dict if necessary
        if trial_generator is None:
            self._trial_generator = DefaultTrialGenerator(commander)
        elif isinstance(trial_generator, BaseTrialGenerator):
            self._trial_generator = trial_generator
        if isinstance(trial_generator, Mapping):
            self._trial_generator: BaseTrialGenerator = getattr(
                importlib.import_module("tabletop_tasks.trial_generators"),
                trial_generator["class"],
            )(commander, **trial_generator["kwargs"])
            if not isinstance(self._trial_generator, BaseTrialGenerator):
                raise ValueError(
                    "trial_generator class must be an instance of BaseTrialGenerator"
                )

        self._trial_lock = asyncio.Lock()
        self._trial_condition = asyncio.Condition()

    @abstractmethod
    async def run_trial(
        self, trial_spec: TrialSpec, manipulator: ManipulationContextManager
    ) -> TrialFeedback:
        """Run a single trial.

        Subclasses must implement this method to define the trial-specific
        logic including stimulus presentation, response collection, and
        reward delivery. Called after the object has been fetched, presented,
        and moved to the target pose.

        Args:
            trial_spec: Specification for the current trial, containing
                object ID, pose, arm assignment, and occlusion settings.
            manipulator: ManipulationContextManager for the robot group
                executing this trial.

        Returns:
            TrialFeedback with behavioral measures from the trial,
            or empty TrialFeedback if no behavioral data collected.
        """

    async def _occlude_and_lock(self):
        """Occlude smartglass and lock arms concurrently.

        Ensures safety before robot motion by blocking the subject's view
        and constraining both arms. Waits for both operations to complete
        before returning.
        """
        async with asyncio.TaskGroup() as tg:
            tg.create_task(self.commander.lock_arm("both"))
            tg.create_task(self.commander.occlude_smartglass())

    def _publish_phase(self, event_type: int, trial_spec: TrialSpec) -> None:
        self.commander.publish_task_event(
            event_type,
            trial_number=trial_spec.trial_number,
            group_name=trial_spec.group_name,
            object_id=trial_spec.object_id,
        )
        attempt = _active_attempt.get()
        if attempt is not None:
            self._publish_attempt(
                attempt, "trial_phase", event_type=event_type
            )

    def _publish_attempt(self, attempt, kind, **fields):
        publisher = getattr(self.commander, "publish_task_detail", None)
        if publisher is not None:
            spec = attempt.spec
            publisher(
                kind,
                attempt_id=attempt.attempt_id,
                trial_number=spec.trial_number,
                group_name=spec.group_name,
                object_id=spec.object_id,
                retry_of_trial_number=getattr(
                    spec, "retry_of_trial_number", None
                ),
                **fields,
            )

    def _commit_behavior(self, feedback: TrialFeedback, **response) -> None:
        """Once the response is accepted it cannot be retried as a new exposure."""
        attempt = _active_attempt.get()
        if attempt is not None:
            attempt.feedback = feedback
            if response:
                self._publish_attempt(
                    attempt,
                    "behavior_response",
                    reaction_time_s=feedback.reaction_time,
                    timeout=feedback.timeout,
                    **response,
                )

    async def _command_reveal(
        self, trial_spec: TrialSpec, *, reward=False
    ) -> None:
        # Timestamp host intent before the service call. A timeout/cancellation
        # after dispatch is NOT evidence that the pane was transparent.
        self._publish_phase(
            task_events.REWARD_REVEAL_COMMANDED
            if reward
            else task_events.SMARTGLASS_REVEAL_COMMANDED,
            trial_spec,
        )
        await self.commander.reveal_smartglass()

    async def _run_one_trial_attempt(
        self, trial_spec: TrialSpec
    ) -> TrialFeedback | None:
        """Execute a single trial with object manipulation.

        Orchestrates the complete trial sequence:
        1. Reset any previous object manipulation state
        2. Fetch the object from storage
        3. Lock arms and reveal object
        4. Move object to target pose
        5. Run trial-specific logic (stimulus, response, reward)
        6. Occlude smartglass and lock arms
        7. Return object to storage

        Args:
            trial_spec: Specification for the trial to execute.

        Returns:
            TrialFeedback from run_trial(), or None if the manipulation
            context exits unexpectedly (e.g., due to emergency stop).
        """
        presented: bool = False
        reached_presentation: bool = False
        unpresented: bool = False
        try:
            async with self.commander.manipulation_context(
                trial_spec.group_name
            ) as manipulator:
                if trial_spec.object_id == manipulator.current_manipulation_id:
                    assert manipulator.current_manipulation_id is not None
                    try:
                        await manipulator.reset_object(
                            manipulator.current_manipulation_id
                        )
                    except StateTransitionError:
                        await manipulator.reset_manipulation()
                else:
                    await manipulator.reset_manipulation()

                await manipulator.fetch_object(trial_spec.object_id)

                await self._trial_lock.acquire()
                presented = True

                await manipulator.present_object(trial_spec.object_id)

                await manipulator.plan_and_move(goal=trial_spec.object_pose)

                self._publish_phase(TaskEvent.TRIAL_PRESENTED, trial_spec)
                reached_presentation = True
                feedback = await self.run_trial(trial_spec, manipulator)
                self._commit_behavior(feedback)

                await self._occlude_and_lock()
                self._publish_phase(TaskEvent.TRIAL_DEPRESENTING, trial_spec)
                await manipulator.unpresent_object(trial_spec.object_id)

                unpresented = True
                self._trial_lock.release()

                return feedback
        except ManipulationContextExitedError as error:
            error.reached_presentation = (
                error.reached_presentation or reached_presentation
            )
            raise
        finally:
            if presented and not unpresented:
                self._trial_lock.release()

    async def _run_one_trial(
        self, trial_spec: TrialSpec
    ) -> TrialFeedback | None:
        """Publish exactly one terminal outcome for the logical trial."""
        outcome = task_events.TRIAL_FAILED
        try:
            feedback = await self._retry_trial(trial_spec)
        except asyncio.CancelledError:
            outcome = (
                task_events.TRIAL_FAILED
                if self.commander.rig_safety_faulted
                else task_events.TRIAL_CANCELLED
            )
            raise
        else:
            if feedback is None:
                outcome = task_events.TRIAL_FAILED
            elif feedback.timeout:
                outcome = task_events.TRIAL_TIMED_OUT
            else:
                outcome = task_events.TRIAL_COMPLETED
            return feedback
        finally:
            self._publish_phase(outcome, trial_spec)

    async def _retry_trial(
        self, trial_spec: TrialSpec
    ) -> TrialFeedback | None:
        """Run a trial with at most one immediate planning-failure restart.

        The retry is local to this task invocation, so the generator does not
        advance or enqueue the trial for later. A second failure is reported as
        normal failed feedback, leaving the object eligible for future trials.
        """
        reached_presentation = False
        for attempt in range(2):
            attempt_state = _TrialAttempt(trial_spec, uuid.uuid4().hex)
            token = _active_attempt.set(attempt_state)
            end = "failed"
            error_text = None
            try:
                self._publish_attempt(
                    attempt_state, "attempt_started", local_attempt=attempt + 1
                )
                feedback = await self._run_one_trial_attempt(trial_spec)
                end = "finished" if feedback is not None else "failed"
                return feedback
            except ManipulationContextExitedError as error:
                error_text = str(error)
                reached_presentation = (
                    reached_presentation or error.reached_presentation
                )
                if attempt_state.feedback is not None:
                    # The manipulation context already recovered to a safe
                    # state. Preserve the completed behavioral outcome instead
                    # of repeating stimulus presentation, response or reward.
                    end = "post_behavior_failure"
                    if self.commander.rig_safety_faulted:
                        raise
                    self.log(
                        f"Trial {trial_spec.trial_number} stopped after behavioral "
                        "commit; preserving response without replay",
                        severity="WARN",
                    )
                    return attempt_state.feedback
                if not _planning_error_only(error.recovered_error):
                    self.log(
                        f"Trial {trial_spec.trial_number} recovery was not "
                        "planning-only; not restarting it automatically",
                        severity="ERROR",
                    )
                    return None

                if attempt == 1:
                    if not reached_presentation:
                        self.commander.publish_task_event(
                            TaskEvent.OBJECT_MISS,
                            trial_number=trial_spec.trial_number,
                            group_name=getattr(trial_spec, "group_name", ""),
                            object_id=trial_spec.object_id,
                        )
                    self.log(
                        f"Trial {trial_spec.trial_number} for "
                        f"{trial_spec.object_id} failed planning after its one "
                        "immediate retry; continuing without blacklisting the "
                        "object",
                        severity="ERROR",
                    )
                    return None

                self.log(
                    f"Trial {trial_spec.trial_number} for "
                    f"{trial_spec.object_id} failed planning; restarting the "
                    "same trial immediately (retry 1/1)",
                    severity="WARN",
                )
                self._publish_phase(
                    task_events.TRIAL_ATTEMPT_RETRYING, trial_spec
                )
            except asyncio.CancelledError:
                end = "cancelled"
                raise
            except BaseException as error:
                error_text = str(error)
                raise
            finally:
                _active_attempt.reset(token)
                self._publish_attempt(
                    attempt_state,
                    "attempt_ended",
                    status=end,
                    error=error_text,
                    behavior_committed=attempt_state.feedback is not None,
                )
            # Let any currently presented opposite-arm trial finish before
            # the restart. The failed attempt has already been finalized.
            async with self._trial_lock:
                pass

        raise AssertionError("bounded trial retry loop exited unexpectedly")

    async def _run_trials_asynchronously(self):
        """Run trials concurrently across multiple robot groups.

        Implements adaptive trial sequencing: pulls trials from the generator,
        dispatches them to available robots, and sends feedback back when each
        trial completes. If the generator requests a robot that is currently
        busy, waits for at least one trial to complete before proceeding.

        Occlude smartglass and lock arms at the start to ensure safety.
        """
        # Occlude smartglass and lock arms before starting
        await self._occlude_and_lock()

        active_trials: dict[str, asyncio.Task[TrialFeedback | None] | None] = {
            x: None for x in self.commander.robot_names
        }
        active_specs: dict[str, TrialSpec | None] = {
            x: None for x in self.commander.robot_names
        }
        loop = asyncio.get_running_loop()
        first_group = None
        second_group_not_before = None

        async with asyncio.TaskGroup() as tg:
            for next_spec in self._trial_generator:
                if active_trials[next_spec.group_name] is None:
                    if self._startup_pickup_stagger_s > 0.0:
                        if first_group is None:
                            first_group = next_spec.group_name
                            second_group_not_before = (
                                loop.time() + self._startup_pickup_stagger_s
                            )
                        elif (
                            second_group_not_before is not None
                            and next_spec.group_name != first_group
                        ):
                            delay = second_group_not_before - loop.time()
                            second_group_not_before = None
                            if delay > 0.0:
                                self.log(
                                    f"Staggering first {next_spec.group_name} pickup "
                                    f"by {delay:.2f}s after dispatching {first_group}"
                                )
                                await asyncio.sleep(delay)
                    active_specs[next_spec.group_name] = next_spec
                    active_trials[next_spec.group_name] = tg.create_task(
                        self._run_one_trial(next_spec)
                    )
                    continue

                self.log(
                    f"The next trial spec requested the robot "
                    f"{next_spec.group_name}, but this robot is "
                    f"already being used for an active trial. "
                    f"Waiting for any trials to finish.",
                    severity="WARN",
                )

                await asyncio.wait(
                    [x for x in active_trials.values() if x is not None],
                    return_when=asyncio.FIRST_COMPLETED,
                )
                for group_name, active_trial in active_trials.items():
                    if active_trial is not None and active_trial.done():
                        active_spec = active_specs[group_name]
                        assert active_spec is not None
                        feedback = await active_trial
                        self._trial_generator.send(active_spec, feedback)
                        active_trials[group_name] = None
                        active_specs[group_name] = None
                        break

    async def run(self) -> None:
        """Run the complete task with asynchronous trial execution.

        Executes trials from the trial generator concurrently across
        multiple robot groups. For each trial: fetches object, presents it
        at the target pose, runs trial-specific logic, and returns object.

        Automatically manages smartglass occlusion and arm locks for safety.
        Sends trial feedback back to the generator for adaptive sequencing.

        Override this method in subclasses for custom task structures.
        """
        cancelled = False
        try:
            await self._run_trials_asynchronously()
        except asyncio.CancelledError:
            # Commander cancellation has already stopped both trajectory
            # goals. Do not start new lock/return/IDLE motions after Ctrl-C.
            cancelled = True
            raise
        finally:
            if cancelled:
                self.log(
                    "Task cancelled; skipping motion cleanup after stopping "
                    "active robot executions",
                    severity="WARN",
                )
            else:
                # A following trial normally returns the previous object to its
                # mount. Finite tasks have no following trial, so leave the rig
                # in the same safe, idle state explicitly.
                await self._occlude_and_lock()
                if self.commander.rig_safety_faulted:
                    self.log(
                        "Skipping manipulation reset because a fatal UR safety "
                        "fault is latched; operator recovery is required.",
                        severity="ERROR",
                    )
                else:
                    for group_name in self.commander.robot_names:
                        async with self.commander.manipulation_context(
                            group_name
                        ) as manipulator:
                            await manipulator.reset_manipulation(
                                reset_to_idle=True
                            )
