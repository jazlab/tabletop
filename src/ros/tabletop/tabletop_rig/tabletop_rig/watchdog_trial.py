"""Standstill and clear evidence for each opt-in watchdog interruption."""

import math
import threading
from contextvars import ContextVar

FRESH = 0.100
TRIAL_DEADLINE = 0.300
CLEAR_SECONDS = 1.0
MAX_HOLD = 30.0
JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
watchdog_replan_start = ContextVar("watchdog_replan_start", default=None)
PRESENTATION_STEPS = frozenset({"present_object", "unpresent_object"})
OBJECT_RESET_STEPS = frozenset(
    {"reset_object", "_reset_approach", "_reset_during_cleanup"}
)
FIXED_TARGET_MOVE = "plan_and_move:absolute"
WATCHDOG_REPLAN_STEPS = (
    PRESENTATION_STEPS | OBJECT_RESET_STEPS | {FIXED_TARGET_MOVE}
)


def validate_stopped_positions(expected, observed):
    if any(
        name not in observed
        or not math.isfinite(observed[name])
        or abs(observed[name] - angle) > 0.01
        for name, angle in expected.items()
    ):
        raise ValueError("Plan state does not match measured standstill")


class StandstillEvidence:
    """Use advancing source and receipt times; never infer stillness from silence."""

    def __init__(self):
        self.lock = threading.Lock()
        self.begin = None
        self.joints = {}
        self.sensor = None
        self.clear_since = None
        self.max_sensor_source = None

    def joint(self, arm, source, now, ros_now, positions, velocities):
        with self.lock:
            old = self.joints.get(arm)
            good = (
                0 <= ros_now - source < FRESH
                and (old is None or source > old[0])
                and len(positions) == len(velocities) == len(JOINTS)
                and all(map(math.isfinite, positions))
                and all(
                    math.isfinite(v) and abs(v) <= 0.01 for v in velocities
                )
            )
            if not good:
                self.joints.pop(arm, None)
                self.clear_since = None
                return
            continuous = (
                old is not None
                and now - old[1] < FRESH
                and source - old[0] < FRESH
                and max(abs(a - b) for a, b in zip(positions, old[3])) < 0.003
            )
            self.joints[arm] = (
                source,
                now,
                old[2] if continuous else now,
                old[3] if continuous else positions,
            )
            if not continuous:
                self.clear_since = None

    def _still(self, now, ros_now):
        return len(self.joints) == 2 and all(
            now - receipt < FRESH
            and 0 <= ros_now - source < FRESH
            and now - since >= 0.1
            for source, receipt, since, _ in self.joints.values()
        )

    def begin_clear(self, now, ros_now):
        with self.lock:
            if not self._still(now, ros_now):
                return False
            self.begin = (now, ros_now)
            self.clear_since = None
            return True

    def reading(self, source, now, ros_now, clear):
        with self.lock:
            old = self.sensor
            previous_max = self.max_sensor_source
            if 0 <= ros_now - source < FRESH and (
                previous_max is None or source > previous_max
            ):
                self.max_sensor_source = source
            if (
                not clear
                or self.begin is None
                or source <= self.begin[1]
                or not 0 <= ros_now - source < FRESH
                or (previous_max is not None and source <= previous_max)
                or not self._still(now, ros_now)
            ):
                self.clear_since = None
                return
            self.sensor = (source, now)
            if (
                self.clear_since is None
                or old is None
                or now - old[1] >= FRESH
                or source - old[0] >= FRESH
            ):
                self.clear_since = now

    def ready(self, now, ros_now):
        with self.lock:
            return (
                self.clear_since is not None
                and self.sensor is not None
                and self.sensor[1] - self.clear_since >= CLEAR_SECONDS
                and now - self.sensor[1] < FRESH
                and 0 <= ros_now - self.sensor[0] < FRESH
                and self._still(now, ros_now)
            )

    def stopped_positions(self):
        with self.lock:
            return {
                f"{arm}_{joint}": angle
                for arm, (_, _, _, positions) in self.joints.items()
                for joint, angle in zip(JOINTS, positions)
            }


class WatchdogTrial:
    def __init__(self):
        self.evidence = None
        self.held = False
        self.restart_blocked: str | None = None
        self.steps = {}
        self.storage_groups: set[str] = set()
        self.job = None
        self.closed = False
        self.measured_start = None
        self.hold_id = 0
        self.hold_breaks = 0
        self.hold_laser_broken = None
        self.interrupted_trials = []
