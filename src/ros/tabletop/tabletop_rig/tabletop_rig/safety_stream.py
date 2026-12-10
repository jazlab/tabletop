"""Thread-safe receipt deadline for a safety stream (host monotonic seconds)."""

import math
import threading
import time

# Only for the dispatch-inhibited phase. Never used for an active trajectory.
INHIBITED_STARTUP_SECONDS = 1.0


class SafetyStreamDeadline:
    """Once armed, neither a late packet nor a clock resync can erase a gap."""

    def __init__(self, timeout: float, *, clock=time.monotonic):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError(
                "Safety stream timeout must be finite and positive"
            )
        self.timeout = timeout
        self._clock = clock
        self._lock = threading.Condition()
        self._last = None
        self._source_ns = None
        self._sequence = 0
        self._clear = False
        self._limit = timeout
        self._trial_enabled = False
        self._inhibited = False
        self._armed = False
        self._failure: str | None = None

    def _check(self, now: float) -> str | None:
        if self._armed and self._failure is None:
            if self._last is None:
                self._failure = "no /teensy/sensor sample received at startup"
            elif now - self._last >= self._limit:
                self._failure = (
                    f"/teensy/sensor silent for {now - self._last:.3f}s "
                    f"(limit {self._limit:.3f}s)"
                )
        return self._failure

    def received(
        self, source_ns: int | None = None, clear: bool = False
    ) -> str | None:
        with self._lock:
            now = self._clock()
            failure = self._check(now)
            self._last = now
            self._sequence += 1
            self._source_ns = source_ns
            self._clear = clear
            return failure

    def fresh(self) -> bool:
        with self._lock:
            return (
                self._last is not None
                and self._clock() - self._last < self.timeout
            )

    def arm(self, *, inhibited: bool = False) -> None:
        with self._lock:
            if self._armed:
                raise RuntimeError("Safety stream is already armed")
            self._inhibited = inhibited
            self._trial_enabled = False
            self._limit = (
                INHIBITED_STARTUP_SECONDS if inhibited else self.timeout
            )
            self._armed = True
            self._check(self._clock())

    def receipt_sequence(self) -> int:
        with self._lock:
            return self._sequence

    def promote(self, after_seq: int, after_ns: int, now_ns: int) -> bool:
        """One-way handoff; a queued preflight sample cannot release dispatch."""
        with self._lock:
            now = self._clock()
            if not self._armed or not self._inhibited or self._check(now):
                return False
            if not (
                self._sequence > after_seq
                and self._clear
                and self._last is not None
                and now - self._last < self.timeout
                and self._source_ns is not None
                and after_ns < self._source_ns <= now_ns
                and now_ns - self._source_ns < self.timeout * 1e9
            ):
                return False
            self._limit = self.timeout
            self._inhibited = False
            self._lock.notify_all()  # Recompute any pending one-second sleep.
            return True

    def dispatch_status(self) -> tuple[str | None, bool]:
        with self._lock:
            failure = self._check(self._clock())
            return failure, self._armed and not self._inhibited and not failure

    def disarm(self) -> None:
        with self._lock:
            self._armed = False
            self._lock.notify_all()

    def use_trial_deadline(self, timeout: float) -> None:
        """Change only the receipt watchdog; the ordinary clear gate stays strict."""
        with self._lock:
            if (
                not self._armed
                or self._inhibited
                or self._check(self._clock())
            ):
                raise RuntimeError(
                    "Cannot start watchdog trial on an unsafe stream"
                )
            self._limit = timeout
            self._trial_enabled = True
            self._lock.notify_all()

    def finish_trial_hold(self) -> None:
        """Caller must hold dispatch inhibited until independent evidence passes."""
        with self._lock:
            if (
                not self._armed
                or not self._trial_enabled
                or self._inhibited
                or self._failure is None
            ):
                raise RuntimeError("No armed watchdog trial hold to finish")
            if self._clock() - self._last >= self.timeout:
                raise RuntimeError("Sensor stale at watchdog handoff")
            self._failure = None
            # Clear this outage, not the opt-in receipt limit. The handoff
            # above still requires the normal (stricter) receipt freshness.
            self._lock.notify_all()

    def wait_for_trial_rearm(self, failure: str) -> None:
        """Wait for this latch to clear, change to a new outage, or disarm."""
        with self._lock:
            # Each latched outage is a distinct object, even when consecutive
            # outages format to the same displayed duration.
            self._lock.wait_for(
                lambda: not self._armed or self._failure is not failure
            )

    def failure(self) -> str | None:
        with self._lock:
            return self._check(self._clock())

    def watch(self) -> str | None:
        """Sleep until the deadline, promotion or teardown; no per-packet wakeups."""
        with self._lock:
            while self._armed:
                now = self._clock()
                if failure := self._check(now):
                    return failure
                self._lock.wait(self._limit - (now - self._last))
            return None
