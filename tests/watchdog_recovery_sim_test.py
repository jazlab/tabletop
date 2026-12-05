"""Hardware-free replay of one proposed recovery, NOT a Commander feature.

Models two moving arms, delayed stop feedback, a continuous session recording,
and waypoint replanning. No ROS nodes, robot clients, or production launch
options. Time, sensor readings, stop acknowledgements, and poses are synthetic.
"""

from dataclasses import dataclass, field
from math import ceil, dist

import pytest


@dataclass
class MockArm:
    pose: tuple[float, float]
    goal: tuple[float, float]
    object_id: str
    braking_ms: int
    parked: bool = False
    stop_at_ms: int | None = None
    path: list[tuple[float, float]] = field(default_factory=list)

    def stop(self, now_ms):
        self.path.clear()  # Model cancellation, not a paused trajectory.
        self.stop_at_ms = now_ms
        self.parked = False

    def tick(self, now_ms):
        if self.stop_at_ms is not None and not self.parked:
            if now_ms - self.stop_at_ms >= self.braking_ms:
                self.parked = True
            else:
                x, y = self.pose
                self.pose = (
                    x + 0.001,
                    y,
                )  # Coast from cancellation to standstill.
        elif self.path:
            self.pose = self.path.pop(0)


def mock_replan(start, goal):
    """Produce a new interpolated path in the toy mock's obstacle-free arena."""
    # Include the measured stopped pose, rather than using an old waypoint.
    n = max(1, ceil(dist(start, goal) / 0.05))
    return [
        tuple(a + (b - a) * i / n for a, b in zip(start, goal))
        for i in range(n + 1)
    ]


class Replay:
    def __init__(self):
        self.arms = (
            MockArm((0.1, 0.0), (0.8, 0.0), "object-left", 40),
            MockArm((0.2, 1.0), (0.9, 1.0), "object-right", 80),
        )
        self.active_step = "return-objects"
        self.now = 0
        self.last_rx = 0
        self.last_source = 0
        self.clear_since = None
        self.confirmed_parked = None
        self.mode = "moving"
        self.events = [(0, "recording", "session-1")]
        self.recording_ticks = []
        self.resume_poses = None
        self.allow_replan = True

    def tick(self, sample=None):
        """Advance one simulated millisecond and optionally deliver a reading."""
        self.now += 1
        self.recording_ticks.append(self.now)
        if self.mode == "moving" and self.now - self.last_rx >= 300:
            self.mode = "stopping"
            self.events.append((self.now, "stop-both", self.active_step))
            for arm in self.arms:
                arm.stop(self.now)
        for arm in self.arms:
            arm.tick(self.now)

        if self.mode == "stopping" and all(a.parked for a in self.arms):
            self.mode = "holding"
            self.confirmed_parked = self.now
            self.events.append((self.now, "both-stopped", self.active_step))

        # The mock clear interval requires updates at the expected 10 ms rate;
        # a gap over 30 ms breaks continuity. A frozen timestamp doesn't count.
        if self.now - self.last_rx > 30:
            self.clear_since = None
        if sample is None:
            return
        source, clear = sample
        fresh = (
            self.last_source < source <= self.now and self.now - source <= 30
        )
        if not fresh:
            self.clear_since = None
            return
        self.last_rx = self.now
        self.last_source = source
        if not clear:
            self.clear_since = None
            return
        if self.mode != "holding" or source < self.confirmed_parked:
            return
        if self.clear_since is None:
            self.clear_since = self.now
        if self.now - self.clear_since < 1000:
            return
        if not self.allow_replan or any(not a.object_id for a in self.arms):
            self.mode = "blocked"
            return

        self.resume_poses = tuple(a.pose for a in self.arms)
        for arm in self.arms:
            arm.path = mock_replan(arm.pose, arm.goal)
            arm.stop_at_ms = None
            arm.parked = False
        self.mode = "moving"
        self.events.append((self.now, "replan-step", self.active_step))

    def until(self, ms, readings=True):
        while self.now < ms:
            t = self.now + 1
            self.tick(sample=(t, True) if readings and t % 10 == 0 else None)


def test_250ms_gap_does_not_trigger_the_300ms_simulated_stop():
    run = Replay()
    run.until(249, readings=False)
    run.tick((250, True))
    run.until(1500)
    assert run.events == [(0, "recording", "session-1")]


def test_stops_at_300_and_replans_after_both_arms_park_plus_a_full_clear_second():
    run = Replay()
    starts = tuple(a.pose for a in run.arms)
    for arm in run.arms:
        arm.path = [(0.5, arm.pose[1])] * 301  # Nonempty old trajectory.
    run.until(300, readings=False)
    assert run.mode == "stopping"
    assert run.events[-1] == (300, "stop-both", "return-objects")
    assert all(not a.path for a in run.arms)
    run.until(340)
    assert run.arms[0].parked and not run.arms[1].parked
    assert run.clear_since is None
    run.until(1379)
    assert run.confirmed_parked == run.clear_since == 380
    assert run.mode == "holding"
    run.until(1380)
    assert run.events[-1] == (1380, "replan-step", "return-objects")
    assert run.resume_poses != starts
    assert tuple(a.path[0] for a in run.arms) == run.resume_poses
    run.until(1550)
    assert all(dist(a.pose, a.goal) < 1e-10 for a in run.arms)
    assert run.recording_ticks == list(range(1, 1551))


@pytest.mark.parametrize(
    "disturbance", ["break", "gap", "frozen_stamp", "late_sample"]
)
def test_invalid_readings_reset_the_clear_period(disturbance):
    run = Replay()
    run.until(300, readings=False)
    run.until(980)
    if disturbance == "gap":
        run.until(1030, readings=False)
    elif disturbance == "break":
        run.tick((981, False))
    elif disturbance == "late_sample":
        run.until(1030, readings=False)
        run.tick((985, True))
    else:
        run.tick((980, True))
    run.until(1380)
    assert run.mode == "holding"
    assert run.clear_since in (990, 1040)
    run.until(run.clear_since + 1000)
    assert run.events[-1][1:] == ("replan-step", "return-objects")


@pytest.mark.parametrize(
    "failure", ["no_stop_ack", "unknown_object", "no_path", "no_sensor"]
)
def test_no_automatic_motion_when_a_required_check_fails(failure):
    run = Replay()
    if failure == "no_stop_ack":
        run.arms[1].braking_ms = 10_000
    elif failure == "unknown_object":
        run.arms[0].object_id = ""
    elif failure == "no_path":
        run.allow_replan = False
    run.until(300, readings=False)
    run.until(3000, readings=failure != "no_sensor")
    assert run.resume_poses is None
    assert all(not arm.path for arm in run.arms)
    assert run.recording_ticks[-1] == 3000


def test_second_outage_requires_a_new_stop_and_clear_interval():
    run = Replay()
    run.until(300, readings=False)
    run.until(1380)
    assert run.events[-1] == (1380, "replan-step", "return-objects")
    run.until(1680, readings=False)
    assert run.events[-1] == (1680, "stop-both", "return-objects")
    run.until(2759)
    assert run.mode == "holding"
    assert run.events[-1] == (1760, "both-stopped", "return-objects")
    run.until(2760)
    assert run.events[-1] == (2760, "replan-step", "return-objects")
