"""Shared scheduling and retry bookkeeping for the ordered and random policies."""

from abc import abstractmethod
from collections.abc import Mapping
from typing import Any, Literal

from tabletop_rig.nodes import Commander
from tabletop_rig.utils.ros import pose_stamped_msg

from tabletop_tasks.trial_generators.base import (
    BaseTrialGenerator,
    TrialFeedback,
    TrialSpec,
)


class AlternatingTrialGenerator(BaseTrialGenerator):
    """Schedule both arms; subclasses choose the condition, not the trial identity."""

    def __init__(
        self,
        name: str,
        commander: Commander,
        grouped_object_ids: dict[str, list[str]],
        poses: list[Mapping[str, Any]],
        arms: list[Literal["left", "right", "both"]],
        num_trials: int,
        skip_failed: bool,
    ):
        super().__init__(name, commander)
        # Check if all objects are reachable
        for group_name, object_ids in grouped_object_ids.items():
            not_reachable = set(
                object_ids
            ) - self.commander.reachable_object_ids(group_name)
            if not_reachable:
                raise ValueError(
                    "group_object_ids contains objects not reachable by robot "
                    f"{group_name}: {not_reachable}"
                )

        # Check that num_trials is valid
        if num_trials < 1:
            raise ValueError("num_trials must be at least 1")

        self._grouped_object_ids = grouped_object_ids
        self._largest_group = max(len(x) for x in grouped_object_ids.values())
        self._group_names = list(grouped_object_ids.keys())
        self._poses = [pose_stamped_msg(**pose) for pose in poses]
        self._arms = arms
        self._num_trials = num_trials
        self._skip_failed = skip_failed

        self._trial_counter = 0
        self._last_trial_spec: dict[str, TrialSpec | None] = {
            x: None for x in self._group_names
        }
        self._last_feedback_group: str | None = None
        self._next_group_idx: int = 0

    @abstractmethod
    def _new_condition(self, group_name: str) -> TrialSpec:
        """Choose a condition for an available group."""

    def __next__(self) -> TrialSpec:
        # Feedback frees its own arm; otherwise visit the next group in order.
        if self._last_feedback_group is not None:
            group_name = self._last_feedback_group
            self._last_feedback_group = None
        else:
            group_name = self._group_names[self._next_group_idx]
            self._next_group_idx = (self._next_group_idx + 1) % len(
                self._group_names
            )

        last_trial_spec = self._last_trial_spec[group_name]
        if last_trial_spec is not None:
            return last_trial_spec

        if self._trial_counter >= self._num_trials:
            raise StopIteration

        trial_spec = self._new_condition(group_name)
        self._last_trial_spec[group_name] = trial_spec
        self._trial_counter += 1

        return trial_spec

    def send(self, trial_spec: TrialSpec, feedback: TrialFeedback | None):
        """Process trial feedback from a completed trial.

        Clears the last trial spec for the group on successful feedback.
        If skip_failed is False and feedback is None, retains trial for
        retry. Marks the group as the next candidate for new trials.

        Args:
            trial_spec: Original trial spec from the completed trial.
            feedback: Trial feedback (None indicates failure).
        """
        if trial_spec is not None:
            last_trial_spec = self._last_trial_spec[trial_spec.group_name]
            assert (
                last_trial_spec is not None
                and trial_spec.trial_number == last_trial_spec.trial_number
            )
            if feedback is not None or self._skip_failed:
                self._last_trial_spec[trial_spec.group_name] = None
            else:
                self._last_trial_spec[trial_spec.group_name] = (
                    self._retry_spec(trial_spec)
                )

            self._last_feedback_group = trial_spec.group_name
