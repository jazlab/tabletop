"""Ordered choice trial generator for behavioral experiments.

This module provides a trial generator that cycles through all
combinations of trial parameters in a deterministic order. Uses
itertools.product to create a full factorial design.

With skip_failed=True (the default) the generator is non-adaptive and
ignores feedback; with skip_failed=False it retries a failed trial instead
of advancing, so feedback governs retry behavior.

Example:
    generator = OrderedChoiceAlternating(
        commander=commander,
        grouped_object_ids={"left": ["cup_1"], "right": ["cup_2"]},
        poses=[{"position": [0.5, 0, 0.3]}],
        arms=["left", "right"],
        occlude=[True, False],
        num_trials=100,
    )
"""

from collections.abc import Mapping
from typing import Any, Iterator, Literal

from tabletop_rig.nodes import Commander
from tabletop_rig.utils.ros import pose_stamped_msg

from tabletop_tasks.trial_generators.base import (
    BaseTrialGenerator,
    TrialFeedback,
    TrialSpec,
)


class OrderedChoiceAlternating(BaseTrialGenerator):
    """Trial generator with ordered cycling alternating across robot groups.

    Generates trials by alternating between robot groups, cycling through
    ordered parameter combinations for each group. Creates a full factorial
    design for each group and iterates through combinations, wrapping when
    necessary.

    Parameter order in the product (fastest to slowest varying):
    occlude -> pose -> arm -> object_id

    This generator does not adapt based on feedback.

    Attributes:
        _grouped_object_ids: Dict mapping group names to object lists.
        _poses: List of PoseStamped objects.
        _arms: List of arm assignments.
        _occlude: List of occlusion states.
        _num_trials: Total number of trials to generate.
        _trial_counter: Current trial count.
        _iterators: Dict of iterators per group for parameter cycling.
    """

    def __init__(
        self,
        commander: Commander,
        grouped_object_ids: dict[str, list[str]],
        poses: list[Mapping[str, Any]],
        arms: list[Literal["left", "right", "both"]],
        occlude: list[bool],
        num_trials: int,
        skip_failed: bool = True,
    ):
        """Initialize the ordered choice alternating generator.

        Args:
            commander: Commander instance for robot interaction.
            grouped_object_ids: Dict mapping robot group names to lists
                of object IDs for each group.
            poses: List of pose dictionaries (passed to pose_stamped_msg).
            arms: List of arm assignments to cycle through.
            occlude: List of occlusion states to cycle through.
            num_trials: Total number of trials to generate.
            skip_failed: If False, retries failed conditions; if True, skips
                them (default True).

        Raises:
            ValueError: If num_trials < 1 or objects not reachable by
                their assigned robots.
        """
        super().__init__(
            "ordered_choice_alternating_trial_generator", commander
        )

        # Check if all objects are reachable
        for group_name, object_ids in grouped_object_ids.items():
            not_reachable = set(
                object_ids
            ) - self.commander.reachable_object_ids(group_name)
            if len(not_reachable) > 0:
                raise ValueError(
                    f"group_object_ids contains objects not reachable by robot {group_name}: {not_reachable}"
                )

        # Check that num_trials is valid
        if num_trials < 1:
            raise ValueError("num_trials must be at least 1")

        self._grouped_object_ids = grouped_object_ids
        self._largest_group = max(len(x) for x in grouped_object_ids.values())
        self._group_names = list(grouped_object_ids.keys())
        self._poses = [pose_stamped_msg(**pose) for pose in poses]
        self._arms = arms
        self._occlude = occlude
        self._num_trials = num_trials
        self._skip_failed = skip_failed

        self._trial_counter = 0
        self._last_trial_spec: dict[str, TrialSpec | None] = {
            x: None for x in self._group_names
        }
        self._last_feedback_group: str | None = None
        self._next_group_idx: int = 0

        # Initialize iterators
        self._iterators = {x: self.init_iterator(x) for x in self._group_names}

    def init_iterator(self, group_name: str) -> Iterator[TrialSpec]:
        """Create an infinite iterator for a specific robot group.

        Cycles through all parameter combinations for the group in order:
        occlude -> pose -> arm -> object_id. Automatically loops when
        exhausted.

        Args:
            group_name: Name of the robot group for which to create iterator.

        Yields:
            TrialSpec with ordered parameter combinations for the group.
        """
        while True:
            for occlude in self._occlude:
                for pose in self._poses:
                    for arm in self._arms:
                        for object_id in self._grouped_object_ids[group_name]:
                            yield TrialSpec(
                                trial_number=self._allocate_trial_number(),
                                object_id=object_id,
                                group_name=group_name,
                                object_pose=pose,
                                arm=arm,
                                occlude=occlude,
                            )

    def __next__(self) -> TrialSpec:
        """Generate the next trial in sequence.

        Alternates between robot groups, cycling through ordered parameter
        combinations for each group. Returns pending retries before
        generating new trials.

        Returns:
            TrialSpec with the next ordered parameter combination for
            the current group.

        Raises:
            StopIteration: When num_trials have been generated.
        """
        group_name: str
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
        if self._trial_counter >= self._num_trials:
            raise StopIteration

        trial_spec = next(self._iterators[group_name])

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
                self._last_trial_spec[trial_spec.group_name] = self._retry_spec(trial_spec)

            self._last_feedback_group = trial_spec.group_name
