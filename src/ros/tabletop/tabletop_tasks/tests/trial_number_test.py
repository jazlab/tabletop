from unittest.mock import MagicMock

import pytest
from tabletop_tasks.trial_generators import (
    OrderedChoiceAlternating,
    RandomChoiceAlternating,
)
from tabletop_tasks.trial_generators.base import TrialFeedback


@pytest.mark.parametrize(
    "generator_class, occlusion",
    [
        (OrderedChoiceAlternating, {"occlude": [True]}),
        (RandomChoiceAlternating, {"occlude_prob": 1.0}),
    ],
)
def test_generator_retry_does_not_reuse_a_finalized_trial_number(
    generator_class, occlusion
):
    commander = MagicMock()
    commander.reachable_object_ids.return_value = {"object_a"}
    generator = generator_class(
        commander=commander,
        grouped_object_ids={"left_manipulator": ["object_a"]},
        poses=[
            {
                "frame_id": "world",
                "position": [0.0, 0.0, 0.0],
                "orientation": [1.0, 0.0, 0.0, 0.0],
            }
        ],
        arms=["both"],
        num_trials=1,
        skip_failed=False,
        **occlusion,
    )
    first = next(generator)
    generator.send(first, None)
    second = next(generator)
    assert second.trial_number == first.trial_number + 1
    assert second.retry_of_trial_number == first.trial_number
    assert (
        second.object_id == first.object_id
        and second.object_pose == first.object_pose
    )
    generator.send(second, TrialFeedback())
    with pytest.raises(StopIteration):
        next(generator)
