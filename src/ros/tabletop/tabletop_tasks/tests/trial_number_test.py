from unittest.mock import MagicMock

import pytest
from tabletop_tasks.trial_generators import (
    OrderedChoiceAlternating,
    RandomChoiceAlternating,
)
from tabletop_tasks.trial_generators.base import TrialFeedback


@pytest.mark.parametrize(
    "generator_class, occlusion, logger_name",
    [
        (
            OrderedChoiceAlternating,
            {"occlude": [True]},
            "ordered_choice_alternating_trial_generator",
        ),
        (
            RandomChoiceAlternating,
            {"occlude_prob": 1.0},
            "random_choice_alternating_trial_generator",
        ),
    ],
)
def test_generator_retry_does_not_reuse_a_finalized_trial_number(
    generator_class, occlusion, logger_name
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
    commander.get_logger.return_value.get_child.assert_called_once_with(
        logger_name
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


@pytest.mark.parametrize(
    "cls,occlusion",
    [
        (OrderedChoiceAlternating, {"occlude": [True]}),
        (RandomChoiceAlternating, {"occlude_prob": 1.0}),
    ],
)
@pytest.mark.parametrize("skip", [True, False])
def test_feedback_from_second_arm_only_releases_its_own_slot(
    cls, occlusion, skip
):
    commander = MagicMock()
    commander.reachable_object_ids.side_effect = lambda arm: {arm + "_object"}
    generator = cls(
        commander=commander,
        grouped_object_ids={
            "left": ["left_object"],
            "right": ["right_object"],
        },
        poses=[
            {
                "frame_id": "world",
                "position": [0.0, 0.0, 0.0],
                "orientation": [1.0, 0.0, 0.0, 0.0],
            }
        ],
        arms=["both"],
        num_trials=3,
        skip_failed=skip,
        **occlusion,
    )
    left, right = next(generator), next(generator)
    assert (left.group_name, right.group_name) == ("left", "right")
    generator.send(right, None)
    after = next(generator)
    assert (after.group_name, after.object_id) == ("right", "right_object")
    assert after.trial_number == right.trial_number + 1
    assert after.retry_of_trial_number == (
        None if skip else right.trial_number
    )
    assert next(generator) is left  # still waiting for this arm's feedback


def test_ordered_conditions_wrap_in_the_same_order_after_a_full_cycle():
    commander = MagicMock()
    commander.reachable_object_ids.return_value = {"a", "b"}
    generator = OrderedChoiceAlternating(
        commander=commander,
        grouped_object_ids={"right": ["a", "b"]},
        poses=[
            {"position": [x, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]}
            for x in [1.0, 2.0]
        ],
        arms=["left", "right"],
        occlude=[False, True],
        num_trials=17,
    )
    observed = []
    for trial in generator:
        observed.append(
            (
                trial.occlude,
                trial.object_pose.pose.position.x,
                trial.arm,
                trial.object_id,
            )
        )
        generator.send(trial, TrialFeedback())
    cycle = [
        (o, x, arm, obj)
        for o in [False, True]
        for x in [1.0, 2.0]
        for arm in ["left", "right"]
        for obj in ["a", "b"]
    ]
    assert observed == cycle + cycle[:1]
