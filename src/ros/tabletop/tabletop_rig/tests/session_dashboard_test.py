import numpy as np
import pytest
from tabletop_interfaces.msg import TaskEvent
from tabletop_rig.nodes import session_dashboard as dashboard
from tabletop_rig.nodes.session_dashboard import (
    CAMERAS,
    HEIGHT,
    WIDTH,
    SessionHealthState,
    StopControlSnapshot,
    render_dashboard,
)
from tabletop_rig.task_events import TASK_COMPLETED, TASK_FAILED


def _event(
    event_type,
    stamp,
    *,
    session_id="session-1",
    trial=-1,
    group="",
    object_id="",
):
    message = TaskEvent()
    message.header.stamp.sec = int(stamp)
    message.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
    message.event_type = event_type
    message.session_id = session_id
    message.trial_number = trial
    message.group_name = group
    message.object_id = object_id
    return message


def test_session_metrics_persist_until_next_start(tmp_path):
    path = tmp_path / "health.json"
    state = SessionHealthState(path)
    state.record_event(_event(TaskEvent.TASK_STARTED, 100.0), now=1.0)

    state.record_event(
        _event(TaskEvent.TRIAL_DEPRESENTING, 110.0, group="left_manipulator")
    )
    state.record_event(
        _event(
            TaskEvent.TRIAL_PRESENTED,
            114.0,
            trial=1,
            group="right_manipulator",
        )
    )
    state.record_event(
        _event(TaskEvent.TRIAL_DEPRESENTING, 120.0, group="right_manipulator")
    )
    state.record_event(
        _event(
            TaskEvent.TRIAL_PRESENTED, 127.0, trial=2, group="left_manipulator"
        )
    )
    state.record_event(
        _event(TaskEvent.TRIAL_DEPRESENTING, 130.0, group="left_manipulator")
    )
    state.record_event(
        _event(
            TaskEvent.TRIAL_PRESENTED,
            139.0,
            trial=3,
            group="right_manipulator",
        )
    )
    state.record_event(
        _event(TaskEvent.OBJECT_MISS, 142.0, object_id="object_4")
    )
    state.record_event(_event(TASK_COMPLETED, 149.9), now=1.9)
    state.record_event(_event(TaskEvent.TASK_ENDED, 150.0), now=2.0)

    snapshot = state.snapshot(now=3.0, now_epoch=500.0)
    assert snapshot.status == "COMPLETE"
    assert snapshot.duration_seconds == pytest.approx(50.0)
    assert snapshot.trial_count == 3
    assert snapshot.object_misses == 1
    assert snapshot.average_iti_seconds == pytest.approx(20.0 / 3.0)
    assert snapshot.left_lap_seconds == pytest.approx(17.0)
    assert snapshot.right_lap_seconds == pytest.approx(19.0)

    restored = SessionHealthState(path).snapshot()
    assert restored.session_id == "session-1"
    assert restored.trial_count == 3
    assert restored.object_misses == 1

    state.record_event(
        _event(TaskEvent.TASK_STARTED, 200.0, session_id="session-2"),
        now=4.0,
    )
    fresh = state.snapshot(now=5.0, now_epoch=201.0)
    assert fresh.status == "RUNNING"
    assert fresh.session_id == "session-2"
    assert fresh.trial_count == 0
    assert not path.exists()


@pytest.mark.parametrize(
    "logger", ["cam_sync", "rig_namespace.cam_sync", CAMERAS[0]]
)
def test_cumulative_source_and_dds_loss_are_added_in_one_visible_cell(
    tmp_path, monkeypatch, logger
):
    path = tmp_path / "health.json"
    state = SessionHealthState(path)
    camera = CAMERAS[0]
    topic = f"/cam_sync/{camera}/archive_frame"

    def report(stamp, received, drops, failures=0):
        state.record_source_log(
            f"[FLIR_PIPELINE] camera={camera} callbacks={received} "
            f"queue_dropped={drops} publish_failed={failures} sdk_skipped=400",
            stamp,
            logger,
        )

    report(99.0, 1000, 20, 1)
    state.record_transport_log(
        f"Messages lost on transport layer for topic '{topic}'. Total lost: 5"
    )
    # The camera update can reach the dashboard before the task-start event.
    report(104.0, 1500, 24, 2)
    state.record_event(_event(TaskEvent.TASK_STARTED, 100.0))
    report(
        114.0, 2600, 30, 2
    )  # No 109s update, yet all increments are present.
    report(
        110.0, 2100, 28, 2
    )  # Old message cannot reset/double count the tally.
    state.record_transport_log(
        f"Messages lost on transport layer for topic '{topic}'. Total lost: 7"
    )
    state.record_event(_event(TASK_COMPLETED, 114.9))
    state.record_event(_event(TaskEvent.TASK_ENDED, 115.0))
    report(119.0, 3100, 35)
    snapshot = SessionHealthState(path).snapshot()
    assert snapshot.rows[camera].transport_lost == 2
    assert snapshot.rows[camera].source_lost == 11
    assert not snapshot.rows[camera].source_incomplete
    calls = []
    monkeypatch.setattr(
        dashboard,
        "_text",
        lambda _canvas, text, pos, *args: calls.append((text, pos)),
    )
    render_dashboard(snapshot)
    assert ("13", (900, 398 + 5 * 50 + 30)) in calls
    assert all("exact" not in label for label, _ in calls)


def test_camera_source_report_requires_known_camera_and_matching_publisher():
    fields = "callbacks=100 queue_dropped=7 publish_failed=0"
    good_report = f"[FLIR_PIPELINE] camera={CAMERAS[0]} {fields}"
    for publisher in ("cam_sync", "sync_cam_driver"):
        assert (
            dashboard.parse_source_loss(good_report, publisher, 1.0, CAMERAS)[
                0
            ]
            == CAMERAS[0]
        )
    assert (
        dashboard.parse_source_loss(good_report, "unrelated", 1.0, CAMERAS)
        is None
    )
    assert (
        dashboard.parse_source_loss(good_report, CAMERAS[1], 1.0, CAMERAS)
        is None
    )
    assert (
        dashboard.parse_source_loss(
            f"[FLIR_PIPELINE] camera=unknown {fields}",
            "cam_sync",
            1.0,
            CAMERAS,
        )
        is None
    )


def test_source_loss_without_baseline_is_partial_and_restart_is_not_a_negative_delta(
    tmp_path,
):
    state = SessionHealthState(tmp_path / "health.json")
    state.record_event(_event(TaskEvent.TASK_STARTED, 100.0))
    # The first report of a lifetime total is not all from this session.
    state.record_source_log(
        "[EYELINK_SOURCE] received=9000 missing=12 discontinuities=0",
        101.0,
        "eyelink",
    )
    state.record_source_log(
        "[EYELINK_SOURCE] received=10000 missing=16 discontinuities=0",
        102.0,
        "eyelink",
    )
    state.record_source_log(
        "[EYELINK_SOURCE] received=200 missing=2 discontinuities=0",
        103.0,
        "eyelink",
    )
    state.record_source_log(
        "[OPTITRACK_SOURCE] received=10 missing=0 discontinuities=0",
        100.5,
        "optitrack_driver",
    )
    state.record_source_log(
        "[OPTITRACK_SOURCE] received=120 missing=3 discontinuities=0",
        103.0,
        "optitrack_driver",
    )
    rows = state.snapshot(now_epoch=103.0).rows
    assert (
        rows["eyelink"].source_lost == 6 and rows["eyelink"].source_incomplete
    )
    assert (
        rows["optitrack"].source_lost == 3
        and rows["optitrack"].source_incomplete
    )
    for row in ("teensy", "robot_1", "robot_2"):
        assert rows[row].source_lost is None


def test_transport_loss_baseline(tmp_path):
    state = SessionHealthState(tmp_path / "health.json")
    topic = "/cam_sync/left_front_top_cam/meta"
    state.record_transport_log(
        f"Messages lost on transport layer for topic '{topic}'. Total lost: 5"
    )
    state.record_event(_event(TaskEvent.TASK_STARTED, 100.0), now=1.0)
    state.record_transport_log(
        f"Messages lost on transport layer for topic '{topic}'. Total lost: 8"
    )

    camera = CAMERAS[0]
    state.record_component(camera, "metadata", now=1.3)
    state.record_transport_log(
        f"Messages lost on transport layer for topic '{topic}'. Total lost: 2"
    )

    row = state.snapshot(now=1.4, now_epoch=101.0).rows[camera]
    assert row.transport_lost == 5
    assert not hasattr(row, "estimated_lost")
    assert row.streaming == "PARTIAL"
    state.record_component(camera, "JPEG sample", now=1.35)
    assert (
        state.snapshot(now=1.4, now_epoch=101.0).rows[camera].streaming
        == "LIVE"
    )


def test_ttl_a_single_match_in_a_full_minute_is_not_intact(tmp_path):
    state = SessionHealthState(tmp_path / "health.json")
    state.record_event(_event(TaskEvent.TASK_STARTED, 100.0), now=1.0)
    state.record_reference_rise(101.0)
    state.record_ttl_state("eyelink", False, 101.02)
    state.record_ttl_state("eyelink", True, 101.03)
    for reference in range(102, 161):
        state.record_reference_rise(float(reference))

    row = state.snapshot(now=2.0, now_epoch=160.5).rows["eyelink"]
    assert row.ttl_status == "MISS"
    assert "past 60 s" in row.ttl_detail

    row = state.snapshot(now=3.0, now_epoch=161.5).rows["eyelink"]
    assert row.ttl_status == "MISS"
    assert row.ttl_detail.startswith("0/")


def test_twenty_distinct_matches_and_session_scoped_loss(tmp_path):
    state = SessionHealthState(tmp_path / "health.json")
    state.record_event(_event(TaskEvent.TASK_STARTED, 100))
    msg = "Messages lost on transport layer for topic '/markers'. Total lost: "
    state.record_transport_log(msg + "12", 102, "rosbag2_recorder_session_1")
    state.record_event(_event(TASK_FAILED, 150))
    state.record_event(_event(TaskEvent.TASK_ENDED, 151))
    assert (
        SessionHealthState(state.persistence_path).snapshot().status
        == "FAILED"
    )
    state.record_transport_log(msg + "4", 199, "rosbag2_recorder_session_2")
    state.record_event(
        _event(TaskEvent.TASK_STARTED, 200, session_id="session-2")
    )
    state.record_transport_log(msg + "15", 205, "rosbag2_recorder_session_1")
    state.record_transport_log(msg + "17", 206, "rosbag2_recorder_session_2")
    for i in range(20):
        t = 205.0 + i
        state.record_reference_rise(t)
        state.record_ttl_state("eyelink", False, t - 0.1)
        state.record_ttl_state("eyelink", True, t + 0.01)
    snap = state.snapshot(now=99, now_epoch=260)
    assert snap.rows["eyelink"].ttl_status == "INTACT"
    assert snap.rows["optitrack"].transport_lost == 13
    state.record_transport_log(msg + "7", 199.5, "rosbag2_recorder_session_2")
    assert (
        state.snapshot(now=99, now_epoch=260).rows["optitrack"].transport_lost
        == 10
    )


def test_ttl_waits_during_initial_health_window(tmp_path):
    state = SessionHealthState(tmp_path / "health.json")
    state.record_event(_event(TaskEvent.TASK_STARTED, 100.0), now=1.0)
    state.record_reference_rise(101.0)

    row = state.snapshot(now=2.0, now_epoch=120.0).rows["eyelink"]
    assert row.ttl_status == "WAITING"
    assert "Checking TTL" in row.ttl_detail


def test_disk_capacity_and_render(tmp_path):
    state = SessionHealthState(tmp_path / "health.json")
    state.update_disk(tmp_path)
    snapshot = state.snapshot(now=1.0, now_epoch=1.0)

    assert snapshot.disk.path == str(tmp_path)
    assert snapshot.disk.total > 0
    assert snapshot.disk.free >= 0

    frame = render_dashboard(snapshot)
    assert frame.shape == (HEIGHT, WIDTH, 3)


def test_stop_control_render_states(tmp_path):
    state = SessionHealthState(tmp_path / "health.json")
    state.record_event(_event(TaskEvent.TASK_STARTED, 100.0), now=1.0)
    snapshot = state.snapshot(now=2.0, now_epoch=101.0)

    ready = render_dashboard(
        snapshot, StopControlSnapshot(online=True, pending=False)
    )
    pending = render_dashboard(
        snapshot, StopControlSnapshot(online=True, pending=True)
    )

    assert ready.shape == (HEIGHT, WIDTH, 3)
    assert pending.shape == (HEIGHT, WIDTH, 3)
    assert not np.array_equal(ready, pending)


def test_recorder_repeats_and_reset_do_not_double_count_losses(tmp_path):
    state = SessionHealthState(tmp_path / "health.json")
    state.record_event(_event(TaskEvent.TASK_STARTED, 100))
    prefix = (
        "Messages lost on transport layer for topic '/markers'. Total lost: "
    )
    for stamp, total in [(102, 10), (103, 10), (104, 2), (105, 4)]:
        state.record_transport_log(
            prefix + str(total), stamp, "rosbag2_recorder_session_1"
        )
    assert state.snapshot(now_epoch=106).rows["optitrack"].transport_lost == 14
