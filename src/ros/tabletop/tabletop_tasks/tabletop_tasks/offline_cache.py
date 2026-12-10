"""Replay foraging in mock mode, then optimize its native cache separately."""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import shutil
import time
from collections import Counter
from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path

import yaml

ROOT = Path("/offline")
PIPELINES = ("aps_rrt_star", "aps_rrtc_star", "aps_rrtc")


def _write_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def _prepare_task(task, trials):
    tasks = task.get("tasks", [])
    if len(tasks) != 1 or tasks[0].get("class") != "ForagingTask":
        raise ValueError(
            "Offline cache building requires a single ForagingTask"
        )
    kwargs = tasks[0]["kwargs"]
    trial_generator = kwargs["trial_generator"]
    generator = trial_generator["kwargs"]
    if trials is None:
        if trial_generator["class"] != "OrderedChoiceAlternating":
            raise ValueError(
                "Specify --trials for a non-ordered trial generator"
            )
        sizes = [len(ids) for ids in generator["grouped_object_ids"].values()]
        conditions = math.prod(
            len(generator[key]) for key in ("poses", "arms", "occlude")
        )
        # Count before any preflight filtering, so a shorter filtered list
        # still wraps through the mount-to-mount transition at least once.
        trials = len(sizes) * (max(sizes) * conditions + 1)
    generator["num_trials"] = trials
    kwargs["reward_sound"] = False
    return trials


def _eligible(request):
    return (
        request.use_cache
        and request.planning_scene is None
        and request.path_constraints is None
        and request.planning_pipeline != "linear"
    )


def _beats_baseline(raw_s, incumbent_raw_s, savings, minimum):
    # Native lookup is sorted by stored time, before retiming/validation.
    return raw_s < incumbent_raw_s and min(savings) >= minimum


def _joint_vector(state, group):
    return tuple(state.get_joint_group_positions(group))


def _same_branch(trajectory, sample, group):
    end = _joint_vector(trajectory[len(trajectory) - 1], group)
    target = _joint_vector(sample.goal, group)
    return all(abs(q - g) <= 0.005 for q, g in zip(end, target, strict=True))


@dataclass
class Sample:
    request: object
    scene: object
    goal: object
    duration: float
    trial: int


class Capture:
    """Observe only the mock instance's normal, serialized planning requests."""

    def __init__(self, manipulator, active_attempt, options):
        self.manipulator = manipulator
        self.active_attempt = active_attempt
        self.minimum = options["min_saving"]
        self.routes = {}
        self.skipped = Counter()
        self.normalized = None
        self.plan = manipulator._plan_impl
        self.lookup = manipulator._get_cached_trajectory
        self.store = manipulator.cache_trajectories

    def __enter__(self):
        self.manipulator._plan_impl = self.observe
        self.manipulator._get_cached_trajectory = self.lookup_and_observe
        # Keep baseline replay from changing the copy; only reviewed winners
        # are inserted during the search. The source is never mounted writable.
        self.manipulator.cache_trajectories = lambda requests: None
        return self

    def __exit__(self, *_):
        self.manipulator._plan_impl = self.plan
        self.manipulator._get_cached_trajectory = self.lookup
        self.manipulator.cache_trajectories = self.store

    def lookup_and_observe(self, request, cancel_event=None):
        self.normalized = request
        return self.lookup(request, cancel_event)

    def observe(self, request, *, cancel_event=None):
        eligible = _eligible(request)
        self.normalized = None
        trajectory, cache_kwargs = self.plan(
            request, cancel_event=cancel_event
        )
        if not eligible:
            self.skipped["explicit_linear_or_not_cacheable"] += 1
            return trajectory, cache_kwargs
        attempt = self.active_attempt.get()
        if (
            attempt is None
            or len(trajectory) < 2
            or trajectory.duration <= self.minimum
        ):
            return trajectory, cache_kwargs
        normalized = (
            cache_kwargs[0]["request"] if cache_kwargs else self.normalized
        )
        if normalized is None or normalized.start_state is None:
            self.skipped["unsupported_goal"] += 1
            return trajectory, cache_kwargs
        m = self.manipulator
        group = m.group_name
        goal = trajectory[len(trajectory) - 1]
        # Keep the same IK branch, including for Cartesian requests. Distinct
        # starts, ends and timing options are searched independently.
        key = (
            group,
            m.manipulation_state.name,
            m.current_manipulation_id,
            attempt.spec.object_id,
            type(normalized.goal).__name__,
            normalized.velocity_scaling_factor,
            normalized.acceleration_scaling_factor,
            tuple(
                round(x, 2)
                for x in _joint_vector(normalized.start_state, group)
            ),
            tuple(round(x, 2) for x in _joint_vector(goal, group)),
        )
        samples = self.routes.setdefault(key, [])
        if len(samples) < 2 and all(
            s.trial != attempt.spec.trial_number for s in samples
        ):
            samples.append(
                Sample(
                    deepcopy(normalized),
                    m._moveit.get_planning_scene_copy(),
                    deepcopy(goal),
                    trajectory.duration,
                    attempt.spec.trial_number,
                )
            )
        return trajectory, cache_kwargs


def _valid_in_snapshot(manipulator, trajectory, scene):
    manipulator._check_right_base_velocity(
        trajectory.get_robot_trajectory_msg().joint_trajectory
    )
    if not scene.is_path_valid(
        trajectory,
        joint_model_group_name=manipulator.group_name,
        verbose=False,
    ):
        raise ValueError("collision or bounds failure in recorded mock scene")


def _search_route(capture, samples, options):
    from moveit.core.robot_trajectory import RobotTrajectory
    from tabletop_rig.exceptions import PlanningError

    m = capture.manipulator
    cache = m._trajectory_cache
    first = samples[0]
    row = {
        "samples": len(samples),
        "baseline_s": [s.duration for s in samples],
        "attempts": [],
    }
    best = None
    incumbent = math.inf
    try:
        stored = cache.get_trajectories(first.request, validate=False)
        if stored:
            incumbent = stored[0].duration
    except KeyError:
        pass

    for number in range(options["attempts"]):
        planner = PIPELINES[number % len(PIPELINES)]
        sample = samples[number % len(samples)]
        # Use the ordinary planner configuration, post-processing and bounds,
        # with a saved scene instead of the current (end-of-task) scene.
        request = sample.request.model_copy(
            update={
                "goal": sample.goal,
                "pose_link": None,
                "use_cache": False,
                "planning_pipeline": planner,
                "planning_time": options["planning_time"],
            }
        )
        attempt = {"pipeline": planner}
        row["attempts"].append(attempt)
        began = time.monotonic()
        try:
            component, params = m._prepare_planning_component(request)
            response = component.plan(
                m._moveit.moveit_py,
                single_plan_parameters=params,
                planning_scene=sample.scene,
            )
            if not response:
                raise ValueError(f"planner returned {response.error_code}")
            candidate = m._post_process_trajectory(
                response.trajectory, request
            )
            if len(candidate) < 2:
                raise ValueError("empty trajectory")
            _valid_in_snapshot(m, candidate, sample.scene)
            replay_times = []
            for other in samples:
                cache._validate_trajectory_quality(candidate, other.request)
                # The cache rebuilds the trajectory against the query's start
                # state; do the same for the other arm and attached objects.
                anchored = RobotTrajectory(m._moveit.robot_model)
                anchored.joint_model_group_name = m.group_name
                anchored.set_robot_trajectory_msg(
                    other.request.start_state,
                    candidate.get_robot_trajectory_msg(),
                )
                replay = m._post_process_trajectory(anchored, other.request)
                _valid_in_snapshot(m, replay, other.scene)
                cache._validate_trajectory_quality(replay, other.request)
                if not _same_branch(replay, other, m.group_name):
                    raise ValueError(
                        "retimed endpoint differs from the mock replay branch"
                    )
                replay_times.append(replay.duration)
            attempt.update(stored_s=candidate.duration, replay_s=replay_times)
            savings = [
                s.duration - t
                for s, t in zip(samples, replay_times, strict=True)
            ]
            if _beats_baseline(
                candidate.duration, incumbent, savings, options["min_saving"]
            ):
                if best is None or min(savings) > best[0]:
                    best = (min(savings), candidate, replay_times)
        except (PlanningError, ValueError, RuntimeError) as exc:
            attempt["rejected"] = str(exc)
        finally:
            attempt["wall_s"] = time.monotonic() - began

    if best is None:
        row["status"] = "keep_existing"
    else:
        try:
            cache.cache_trajectory(
                best[1], request=first.request, cache_reverse=False
            )
            row.update(
                status="improved",
                worst_saving_s=best[0],
                replay_s=best[2],
                stored_s=best[1].duration,
            )
        except ValueError as exc:
            row.update(status="cache_rejected", reason=str(exc))
    return row


async def run(commander, config=None):
    from contextlib import ExitStack

    from tabletop_interfaces.msg import TaskEvent
    from tabletop_rig.task_events import TASK_COMPLETED, TRIAL_FAILED

    from tabletop_tasks.run import run_tasks
    from tabletop_tasks.tasks.base import _active_attempt

    arms = [
        context._manipulator
        for context in commander._manipulation_contexts.values()
    ]
    if (
        os.environ.get("TABLETOP_OFFLINE_CACHE_BUILD") != "1"
        or os.environ.get("TABLETOP_CACHE_DIR") != str(ROOT)
        or not commander.param("simulate")
        or not arms
        or not all(m._simulate for m in arms)
        or commander._sensor_deadline.dispatch_status() != (None, False)
    ):
        raise RuntimeError(
            "This tool requires tt-cache-build's isolated mock environment"
        )
    if any(
        not Path(m._trajectory_cache.path)
        .resolve()
        .is_relative_to(ROOT / "trajectory_cache")
        or m._trajectory_cache.sort_by != "path_duration"
        for m in arms
    ):
        raise RuntimeError(
            "Requires a duration-sorted native cache inside the candidate directory"
        )

    options = json.loads((ROOT / "options.json").read_text())
    report = {
        "status": "replaying",
        "options": options,
        "routes": [],
        "presentations": [],
    }
    _write_json(ROOT / "report.json", report)
    captured = [Capture(m, _active_attempt, options) for m in arms]
    publish = commander.publish_task_event
    original_response = commander.flic_response_time
    completed = False
    failed = []

    def event(event_type, **kwargs):
        nonlocal completed
        if event_type == TaskEvent.TRIAL_PRESENTED:
            report["presentations"].append(kwargs)
        elif event_type == TASK_COMPLETED:
            completed = True
        elif event_type == TRIAL_FAILED:
            failed.append(kwargs)
        return publish(event_type, **kwargs)

    async def no_response(object_id, timeout):
        await asyncio.sleep(timeout)
        return None

    commander.publish_task_event = event
    commander.flic_response_time = no_response
    try:
        with ExitStack() as stack:
            for capture in captured:
                stack.enter_context(capture)
            await run_tasks(commander, str(ROOT / "replay-task.yaml"))
    finally:
        commander.publish_task_event = publish
        commander.flic_response_time = original_response
        report["failed_trials"] = failed
        _write_json(ROOT / "report.json", report)

    if not completed or not report["presentations"]:
        raise RuntimeError(
            "Mock replay did not complete with a presentation; no optimization performed"
        )
    presented_trials = {p["trial_number"] for p in report["presentations"]}
    routes = []
    for capture in captured:
        for key, samples in capture.routes.items():
            samples = [s for s in samples if s.trial in presented_trials]
            if samples:
                routes.append((capture, key, samples))
    report.update(
        status="searching",
        captured_routes=len(routes),
        skipped={
            cap.manipulator.group_name: dict(cap.skipped) for cap in captured
        },
    )
    _write_json(ROOT / "report.json", report)
    if not routes:
        raise RuntimeError("Mock replay captured no eligible routes")

    routes.sort(key=lambda route: -max(s.duration for s in route[2]))

    def search(capture, samples):
        with capture.manipulator._moveit.planning_lock:
            return _search_route(capture, samples, options)

    selected_routes = routes[: options["max_routes"]]
    for capture, key, samples in selected_routes:
        row = await asyncio.to_thread(search, capture, samples)
        row.update(
            arm=key[0],
            from_state=key[1],
            carried_object=key[2],
            next_object=key[3],
        )
        report["routes"].append(row)
        _write_json(ROOT / "report.json", report)
        print(f"Offline cache {key[:4]}: {row['status']}", flush=True)

    # Reopen the backend to check that persisted candidates are readable,
    # including backends that log a save error rather than throwing it.
    for capture in captured:
        cache = capture.manipulator._trajectory_cache
        cache.close()
        cache.open()
    for (capture, _, samples), row in zip(
        selected_routes, report["routes"], strict=True
    ):
        if row["status"] != "improved":
            continue
        cache = capture.manipulator._trajectory_cache
        try:
            actual = cache.get_trajectories(samples[0].request, validate=False)
        except KeyError:
            actual = []
        if not any(
            abs(trajectory.duration - row["stored_s"]) < 1e-6
            for trajectory in actual
        ):
            row["status"] = "not_retained"
    report["status"] = "complete"
    report["improvements"] = sum(
        r["status"] == "improved" for r in report["routes"]
    )
    _write_json(ROOT / "report.json", report)
    _write_json(
        ROOT / "complete.json",
        {"candidate_only": True, "improvements": report["improvements"]},
    )


run.inhibited_preflight = True


def main():
    parser = argparse.ArgumentParser(
        description="Prepare an isolated offline-cache replay"
    )
    parser.add_argument("--planning-time", type=float, required=True)
    parser.add_argument("--attempts", type=int, required=True)
    parser.add_argument("--min-saving", type=float, required=True)
    parser.add_argument("--trials", type=int)
    parser.add_argument("--max-routes", type=int)
    options = vars(parser.parse_args())
    task = yaml.safe_load((ROOT / "input-task.yaml").read_text())
    options["trials"] = _prepare_task(task, options["trials"])
    preflight = task.get("manipulation_preflight")
    if preflight is not None:
        report_name = preflight.get(
            "report_name", "manipulation_preflight.yaml"
        )
        if Path(report_name).name != report_name or not report_name.endswith(
            ".yaml"
        ):
            raise ValueError("Preflight report must be a YAML basename")
        shutil.copyfile(Path("/rig-cache") / report_name, ROOT / report_name)

    settings = yaml.safe_load((ROOT / "input-commander.yaml").read_text())
    params = settings["/commander"]["ros__parameters"]
    # Allow the mock sensor publisher a little scheduler jitter. Simulation
    # only; the input and installed Commander configurations are not edited.
    teensy = params["teensy_interface"]["safe_to_execute"]
    teensy["max_sensor_delay"] = max(float(teensy["max_sensor_delay"]), 0.5)
    (ROOT / "mock-commander.yaml").write_text(
        yaml.safe_dump(settings, sort_keys=False)
    )
    (ROOT / "replay-task.yaml").write_text(
        yaml.safe_dump(task, sort_keys=False)
    )
    _write_json(ROOT / "options.json", options)


if __name__ == "__main__":
    main()
