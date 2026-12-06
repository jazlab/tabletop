"""Random choice trial generator for behavioral experiments.

This module provides a trial generator that randomly samples trial
parameters from the supplied distributions, alternating between robot
groups (left/right) across trials.

With skip_failed=True (the default) the generator is non-adaptive and
ignores feedback; with skip_failed=False it retries a failed trial instead
of advancing, so feedback governs retry behavior.

Example:
    generator = RandomChoiceAlternating(
        commander=commander,
        grouped_object_ids={"left": ["cup_1"], "right": ["cup_2"]},
        poses=[{"position": [0.5, 0, 0.3]}],
        arms=["left", "right"],
        occlude_prob=0.5,
        num_trials=100,
    )
"""

from collections.abc import Mapping
from typing import Any, Literal

import numpy as np
from tabletop_rig.nodes import Commander

from tabletop_tasks.trial_generators.alternating import (
    AlternatingTrialGenerator,
)
from tabletop_tasks.trial_generators.base import TrialSpec


class RandomChoiceAlternating(AlternatingTrialGenerator):
    """Trial generator with random sampling alternating across robot groups.

    Generates trials by alternating between robot groups, randomly sampling
    parameters for each group. Useful for multi-arm experiments where both
    arms should be actively engaged in trials.

    Failed conditions are retried only when skip_failed is False.

    Attributes:
        _grouped_object_ids: Dict mapping group names to object lists.
        _poses: List of PoseStamped objects to sample from.
        _arms: List of arm assignments to sample from.
        _occlude_prob: Probability of smartglass occlusion.
        _num_trials: Total number of trials to generate.
        _trial_counter: Current trial count.
        _group_names: List of robot group names.
    """

    def __init__(
        self,
        commander: Commander,
        grouped_object_ids: dict[str, list[str]],
        poses: list[Mapping[str, Any]],
        arms: list[Literal["left", "right", "both"]],
        occlude_prob: float,
        num_trials: int,
        skip_failed: bool = True,
    ):
        """Initialize the random choice alternating generator.

        Args:
            commander: Commander instance for robot interaction.
            grouped_object_ids: Dict mapping robot group names to lists
                of object IDs for each group.
            poses: List of pose dictionaries (passed to pose_stamped_msg).
            arms: List of arm assignments to randomly select from.
            occlude_prob: Probability of smartglass occlusion (0.0-1.0).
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
        self._occlude_prob = occlude_prob

    def _new_condition(self, group_name: str) -> TrialSpec:
        object_pose = np.random.choice(self._poses)  # type: ignore[arg-type]
        object_id = np.random.choice(self._grouped_object_ids[group_name])
        arm = np.random.choice(self._arms)
        occlude = np.random.choice(
            [True, False], p=[self._occlude_prob, 1 - self._occlude_prob]
        )
        return TrialSpec(
            trial_number=self._allocate_trial_number(),
            object_id=object_id,
            group_name=group_name,
            object_pose=object_pose,
            arm=arm,
            occlude=occlude,
        )
