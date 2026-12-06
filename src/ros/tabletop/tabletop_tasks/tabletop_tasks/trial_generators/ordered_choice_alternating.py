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

from tabletop_tasks.trial_generators.alternating import (
    AlternatingTrialGenerator,
)
from tabletop_tasks.trial_generators.base import TrialSpec


class OrderedChoiceAlternating(AlternatingTrialGenerator):
    """Trial generator with ordered cycling alternating across robot groups.

    Generates trials by alternating between robot groups, cycling through
    ordered parameter combinations for each group. Creates a full factorial
    design for each group and iterates through combinations, wrapping when
    necessary.

    Parameter order in the product (fastest to slowest varying):
    occlude -> pose -> arm -> object_id

    Failed conditions are retried only when skip_failed is False.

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
            "ordered_choice_alternating_trial_generator",
            commander,
            grouped_object_ids,
            poses,
            arms,
            num_trials,
            skip_failed,
        )
        self._occlude = occlude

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

    def _new_condition(self, group_name: str) -> TrialSpec:
        return next(self._iterators[group_name])
