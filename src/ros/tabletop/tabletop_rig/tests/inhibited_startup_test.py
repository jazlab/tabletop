"""Use a deterministic monotonic clock and independent sensor/ROS timestamps."""

import threading

import pytest
from tabletop_rig.safety_stream import SafetyStreamDeadline


@pytest.mark.parametrize("gap", [0.230, 0.242, 0.313, 0.999])
def test_only_inhibited_startup_tolerates_recorded_gaps(gap):
    now = [0.0]
    d = SafetyStreamDeadline(0.1, clock=lambda: now[0])
    d.received(10, True)
    d.arm(inhibited=True)
    now[0] = gap
    assert d.received(20, True) is None
    assert d.dispatch_status() == (None, False)
    seq = d.receipt_sequence()
    assert not d.promote(
        seq, 19, 21
    )  # Old receipt even if its source clock was ahead.
    d.received(21, True)
    assert d.promote(seq, 20, 22)
    assert d.dispatch_status() == (None, True)
    now[0] += 0.101
    assert "limit 0.100s" in d.received(23, True)
    assert not d.promote(seq, 20, 24)
    with pytest.raises(RuntimeError, match="already armed"):
        d.arm(inhibited=True)


@pytest.mark.parametrize("late_callback", [False, True])
def test_inhibited_outage_latches_even_if_a_new_packet_arrives(late_callback):
    now = [0.0]
    d = SafetyStreamDeadline(0.1, clock=lambda: now[0])
    d.received(10, True)
    d.arm(inhibited=True)
    now[0] = 1.0
    if late_callback:
        d.received(20, True)
    assert "limit 1.000s" in d.failure()
    assert not d.promote(1, 11, 21)


@pytest.mark.parametrize(
    "source,ros_now,clear,receipt_age",
    [
        (99, 101, True, 0.0),
        (110, 105, True, 0.0),
        (101, 101 + 100_000_000, True, 0.01),
        (101, 102, False, 0.01),
        (101, 102, True, 0.101),
    ],
)
def test_handoff_rejects_old_buffered_future_broken_or_stale_sample(
    source, ros_now, clear, receipt_age
):
    now = [0.0]
    d = SafetyStreamDeadline(0.1, clock=lambda: now[0])
    d.received(80, True)
    d.arm(inhibited=True)
    seq = d.receipt_sequence()
    d.received(source, clear)
    now[0] = receipt_age
    assert not d.promote(seq, 100, ros_now)
    assert d.dispatch_status() == (None, False)


def test_watcher_asleep_on_startup_deadline_switches_to_short_motion_deadline():
    d = SafetyStreamDeadline(0.05)
    d.received(1, True)
    d.arm(inhibited=True)
    results = []
    worker = threading.Thread(target=lambda: results.append(d.watch()))
    worker.start()
    try:
        seq = d.receipt_sequence()
        d.received(2, True)
        assert d.promote(seq, 1, 3)
        worker.join(0.5)
        assert not worker.is_alive()
        assert "limit 0.050s" in results[0]
    finally:
        d.disarm()
        worker.join(1)
