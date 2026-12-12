import asyncio
from unittest.mock import AsyncMock, MagicMock

import pytest
from tabletop_tasks.tasks.foraging import ForagingTask
from tabletop_tasks.trial_generators import (
    OrderedChoiceAlternating,
    RandomChoiceAlternating,
)


def make_task(
    trial_groups, *, stagger=None, generator_class=OrderedChoiceAlternating
):
    groups = list(dict.fromkeys(trial_groups)) or ["left", "right"]
    commander = MagicMock(robot_names=groups)
    commander.reachable_object_ids.side_effect = lambda group: {
        f"{group}_object"
    }
    kwargs = (
        {"occlude": [True]}
        if generator_class is OrderedChoiceAlternating
        else {"occlude_prob": 1.0}
    )
    generator = generator_class(
        commander,
        grouped_object_ids={group: [f"{group}_object"] for group in groups},
        poses=[{"position": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]}],
        arms=["both"],
        num_trials=max(1, len(trial_groups)),
        **kwargs,
    )
    task = ForagingTask(
        commander,
        generator,
        stimulus_duration=0,
        delay_duration=0,
        reward_duration=0,
        reward_sound=False,
        reveal_duration=0,
        response_timeout=0,
        startup_pickup_stagger_s=stagger,
    )
    task._occlude_and_lock = AsyncMock()
    task.log = MagicMock()
    return task


@pytest.mark.parametrize(
    "generator_class, override, expected",
    [
        (OrderedChoiceAlternating, None, 5.0),
        (OrderedChoiceAlternating, 0.0, 0.0),
        (RandomChoiceAlternating, None, 0.0),
    ],
)
def test_only_ordered_foraging_defaults_to_stagger(
    generator_class, override, expected
):
    task = make_task([], stagger=override, generator_class=generator_class)
    assert task._startup_pickup_stagger_s == expected


@pytest.mark.parametrize("first_group", ["left", "right"])
def test_only_second_arm_start_is_delayed(first_group):
    second_group = "right" if first_group == "left" else "left"
    task = make_task([first_group, second_group] * 3, stagger=0.1)
    starts = {}

    async def trial(spec):
        starts[spec.trial_number] = (
            spec.group_name,
            asyncio.get_running_loop().time(),
        )
        return None

    task._run_one_trial = trial
    asyncio.run(task._run_trials_asynchronously())

    assert set(starts) == set(range(6))
    assert [starts[n][0] for n in range(2)] == [first_group, second_group]
    assert starts[1][1] - starts[0][1] >= 0.08
    stagger_logs = [
        args
        for args in task.log.call_args_list
        if args.args[0].startswith("Staggering first")
    ]
    assert len(stagger_logs) == 1
    assert f"first {second_group} pickup" in stagger_logs[0].args[0]
    task._occlude_and_lock.assert_awaited_once()


def test_single_arm_does_not_wait_for_stagger():
    task = make_task(["left", "left"], stagger=60.0)
    task._run_one_trial = AsyncMock()

    async def run():
        await asyncio.wait_for(task._run_trials_asynchronously(), timeout=1.0)

    asyncio.run(run())
    assert [
        (call.args[0].group_name, call.args[0].trial_number)
        for call in task._run_one_trial.await_args_list
    ] == [("left", 0), ("left", 1)]


def test_cancelling_during_stagger_never_dispatches_second_arm():
    task = make_task(["left", "right"], stagger=60.0)

    async def run():
        first_started = asyncio.Event()
        first_stopped = asyncio.Event()

        async def trial(spec):
            assert spec.group_name == "left"
            first_started.set()
            try:
                await asyncio.Future()
            finally:
                first_stopped.set()

        task._run_one_trial = trial
        job = asyncio.create_task(task._run_trials_asynchronously())
        await asyncio.wait_for(first_started.wait(), timeout=1.0)
        job.cancel()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(job, timeout=1.0)
        assert first_stopped.is_set()

    asyncio.run(run())
