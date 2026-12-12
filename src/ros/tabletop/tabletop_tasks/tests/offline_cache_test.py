from types import SimpleNamespace

import pytest
from tabletop_tasks.offline_cache import (
    Capture,
    _beats_baseline,
    _eligible,
    _prepare_task,
    _same_branch,
)


def task_config(generator="OrderedChoiceAlternating"):
    return {
        "tasks": [
            {
                "class": "ForagingTask",
                "kwargs": {
                    "stimulus_duration": 1.0,
                    "response_timeout": 5.0,
                    "reward_sound": True,
                    "trial_generator": {
                        "class": generator,
                        "kwargs": {
                            "num_trials": 100_000,
                            "poses": ["one", "two"],
                            "arms": ["both"],
                            "occlude": [False],
                            "grouped_object_ids": {
                                "left": [1, 2, 3],
                                "right": [4, 5],
                            },
                        },
                    },
                },
            }
        ]
    }


def test_ordered_replay_covers_longer_arm_and_wraparound():
    task = task_config()
    assert _prepare_task(task, None) == 14
    kwargs = task["tasks"][0]["kwargs"]
    assert kwargs["trial_generator"]["kwargs"]["num_trials"] == 14
    assert kwargs["stimulus_duration"] == 1.0
    assert kwargs["response_timeout"] == 5.0
    assert not kwargs["reward_sound"]


def test_nonordered_replay_requires_trial_limit():
    task = task_config("RandomChoiceAlternating")
    with pytest.raises(ValueError, match="--trials"):
        _prepare_task(task, None)
    assert _prepare_task(task, 8) == 8


@pytest.mark.parametrize(
    "override",
    [
        {"planning_pipeline": "linear"},
        {"use_cache": False},
        {"planning_scene": object()},
        {"path_constraints": object()},
    ],
)
def test_deliberately_constrained_requests_are_not_optimized(override):
    fields = dict(
        planning_pipeline=None,
        path_constraints=None,
        planning_scene=None,
        use_cache=True,
    )
    assert _eligible(SimpleNamespace(**fields))
    assert not _eligible(SimpleNamespace(**(fields | override)))


def test_must_win_cache_sort_and_every_replay_scene():
    assert _beats_baseline(3.5, 4.0, [0.2, 0.8], 0.15)
    assert not _beats_baseline(4.1, 4.0, [0.2, 0.8], 0.15)
    assert not _beats_baseline(3.5, 4.0, [0.1, 0.8], 0.15)


def test_same_branch_does_not_accept_joint_wrap():
    def state(q):
        return SimpleNamespace(get_joint_group_positions=lambda _: [q, 0.4])

    sample = SimpleNamespace(goal=state(0.1))
    assert _same_branch([state(0.104)], sample, "right")
    assert not _same_branch([state(6.383)], sample, "right")


def test_capture_restores_mock_hooks_after_exception():
    original_plan, original_lookup, original_store = (
        object(),
        object(),
        object(),
    )
    m = SimpleNamespace(
        _plan_impl=original_plan,
        _get_cached_trajectory=original_lookup,
        cache_trajectories=original_store,
    )
    with (
        pytest.raises(RuntimeError, match="cancelled"),
        Capture(m, None, {"min_saving": 0.15}),
    ):
        assert m._plan_impl is not original_plan
        assert m.cache_trajectories([]) is None
        raise RuntimeError("cancelled")
    assert m._plan_impl is original_plan
    assert m._get_cached_trajectory is original_lookup
    assert m.cache_trajectories is original_store
