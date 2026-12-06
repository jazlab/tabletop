"""Accumulate low-rate device and recorder loss reports for the session dashboard."""

import math
import re
from collections import deque
from dataclasses import dataclass

_FIELD = re.compile(r"([a-z_]+)=(\S+)")


@dataclass(frozen=True)
class SourceLossReport:
    stamp: float
    progress: int
    losses: int
    discontinuities: int = 0


def parse_source_loss(message, publisher, stamp, cameras):
    """Return a source row and its cumulative report, or ignore other logs."""
    if not math.isfinite(stamp) or stamp <= 0:
        return None
    logger = publisher.rsplit(".", 1)[-1]
    flir_driver = logger in ("cam_sync", "sync_cam_driver")
    tags = (
        ("[FLIR_PIPELINE] ", flir_driver or logger in cameras),
        ("[OPTITRACK_SOURCE] ", logger == "optitrack_driver"),
        ("[EYELINK_SOURCE] ", logger == "eyelink"),
    )
    prefix = next(
        (tag for tag, allowed in tags if allowed and message.startswith(tag)),
        None,
    )
    if prefix is None:
        return None
    fields = dict(_FIELD.findall(message[len(prefix) :]))
    try:
        if prefix == "[FLIR_PIPELINE] ":
            row = fields["camera"]
            if row not in cameras or (logger in cameras and row != logger):
                return None
            progress = int(fields["callbacks"])
            losses = int(fields["queue_dropped"]) + int(
                fields["publish_failed"]
            )
            discontinuities = 0
        else:
            row = "optitrack" if prefix == "[OPTITRACK_SOURCE] " else "eyelink"
            progress = int(fields["received"])
            losses = int(fields["missing"])
            discontinuities = int(fields["discontinuities"])
        if min(progress, losses, discontinuities) < 0:
            return None
    except (KeyError, ValueError):
        return None
    return row, SourceLossReport(stamp, progress, losses, discontinuities)


class SourceLossTally:
    """Take deltas of source-side counts; a lost update does not lose its counts."""

    def __init__(self, freshness_seconds):
        self.freshness_seconds = freshness_seconds
        self.history = deque(maxlen=16)
        self.start = None
        self.last = None
        self.losses = None
        self.partial = True

    def begin(self, stamp):
        self.start = stamp
        self.last = None
        self.losses = None
        self.partial = True
        for report in self.history:
            self._apply(report)

    def end(self):
        self.start = None

    def record(self, report):
        if self.history and report.stamp <= self.history[-1].stamp:
            return  # Do not count duplicate or out-of-order reports as a reset.
        self.history.append(report)
        if self.start is not None:
            self._apply(report)

    def _apply(self, report):
        if report.stamp <= self.start:
            if self.start - report.stamp <= self.freshness_seconds:
                self.last = report
                self.losses = 0
                self.partial = False
            return
        previous = self.last
        self.last = report
        if previous is None:
            # Do not add the source's entire lifetime tally on late join.
            self.losses = 0
            self.partial = True
        elif (
            report.progress < previous.progress
            or report.losses < previous.losses
            or report.discontinuities < previous.discontinuities
        ):
            # Current counts are from the new process/recording. Anything
            # between the old final report and reset is not recoverable.
            self.losses += report.losses
            self.partial = True
        else:
            self.losses += report.losses - previous.losses
            if report.discontinuities > previous.discontinuities:
                self.partial = True

    def value(self, now_epoch):
        incomplete = (
            self.partial
            or self.last is None
            or self.last.stamp <= self.start
            or now_epoch - self.last.stamp > self.freshness_seconds
        )
        return self.losses, incomplete


class TransportLossTally:
    """Convert cumulative recorder reports into per-topic post-start deltas.

    The caller serializes updates and filters reports by session and publisher.
    """

    def __init__(self):
        self._totals: dict[tuple[str, str], int] = {}
        self._startup_loss: dict[tuple[str, str], int] = {}
        self._poststart_keys: set[tuple[str, str]] = set()
        self.by_topic: dict[str, int] = {}

    def begin(self):
        self.by_topic = {}
        self._startup_loss = self._totals.copy()
        self._poststart_keys.clear()

    def end(self):
        self._totals.clear()

    def record(
        self,
        publisher: str,
        topic: str,
        current: int,
        *,
        running: bool,
        before_start: bool,
    ) -> None:
        key = (publisher, topic)
        previous = self._totals.get(key)
        if before_start:
            # /rosout and task events use different subscriptions. A startup
            # total arriving late still belongs to startup, even if we've
            # already displayed part of it as post-start loss.
            old = self._startup_loss.get(key, 0)
            if current > old:
                self._startup_loss[key] = current
                if key in self._poststart_keys:
                    self.by_topic[topic] = max(
                        0,
                        self.by_topic.get(topic, 0) - (current - old),
                    )
                else:
                    self._totals[key] = current
            return
        self._totals[key] = current
        if not running:
            return
        self._poststart_keys.add(key)
        if previous is None or current < previous:
            increment = current
        else:
            increment = current - previous
        self.by_topic[topic] = self.by_topic.get(topic, 0) + increment
