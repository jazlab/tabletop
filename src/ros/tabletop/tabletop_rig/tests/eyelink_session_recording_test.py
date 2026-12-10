"""An EDF belongs to the named recording, not its sample subscribers."""

import json
import re
import threading
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.serialization import serialize_message
from rclpy.time import Time
from tabletop_interfaces.msg import EyelinkBatch
from tabletop_interfaces.srv import EyelinkSessionRecording
from tabletop_rig.nodes import eyelink


@pytest.fixture
def capture(tmp_path, monkeypatch):
    session_dir = tmp_path / "session_test"
    session_dir.mkdir()
    latest = tmp_path / "latest"
    latest.symlink_to(session_dir)
    monkeypatch.setattr(eyelink, "validate_recording_environment", Mock())
    tracker = Mock()
    tracker.startRecording.return_value = 0

    def receive(name, destination):
        assert name == tracker.openDataFile.call_args.args[0]
        return Path(destination).write_bytes(b"full recording")

    tracker.receiveDataFile.side_effect = receive
    node = SimpleNamespace(
        simulate=False,
        tracker=tracker,
        session_bag_dir=str(latest),
        sample_publisher=SimpleNamespace(topic_name="/eyelink/sample_array"),
        get_subscriptions_info_by_topic=Mock(),
        _retrieval_lock=threading.RLock(),
        _subscribers_lock=threading.Lock(),
        _retrieving=False,
        _has_subscribers=False,
        _recording_active=threading.Event(),
        _active_session_dir=None,
        _finished_session_name=None,
        _last_finalization_error=None,
        _last_retrieval_stats=eyelink.EyelinkRetrievalStats(samples=10000),
        goal_ongoing=False,
        log=Mock(),
        param=Mock(return_value=None),
        eye_available=Mock(return_value=eyelink.EyeAvailable.BINOCULAR),
        _start_sample_retrieval_loop=Mock(),
        _stop_sample_retrieval_loop=Mock(),
        _queue_csv_conversion=Mock(),
    )
    for method in (
        "_validate_session_bag_dir",
        "_start_session_recording",
        "_configure_sample_data",
        "_open_data_file",
        "_close_data_file",
        "_write_retrieval_report",
        "start_retrieval",
        "stop_retrieval",
        "session_recording_callback",
        "sample_publisher_matched_callback",
    ):
        setattr(
            node, method, MethodType(getattr(eyelink.Eyelink, method), node)
        )
    return node, session_dir


def call(node, start, name="session_test"):
    return node.session_recording_callback(
        EyelinkSessionRecording.Request(session_name=name, start=start),
        EyelinkSessionRecording.Response(),
    )


def matched(node, *names):
    node.has_subscribers = bool(names)
    node.get_subscriptions_info_by_topic.return_value = [
        SimpleNamespace(node_name=name) for name in names
    ]
    node.sample_publisher_matched_callback(
        SimpleNamespace(current_count=len(names))
    )


def test_probe_exit_and_mid_run_disconnect_do_not_split_edf(capture):
    node, session_dir = capture
    matched(node, "rosbag2_recorder", "robot_recording_preflight")
    node.tracker.startRecording.assert_not_called()
    assert call(node, True).success
    assert call(node, True).success

    matched(node)
    matched(node, "rosbag2_recorder")
    matched(node)
    matched(node, "rosbag2_recorder", "viewer")
    assert node._retrieving
    reserved = json.loads((session_dir / "eyelink_capture.json").read_text())
    assert re.fullmatch(r"[A-Z2-7]{8}\.edf", reserved["tracker_edf_name"])
    node.tracker.openDataFile.assert_called_once_with(
        reserved["tracker_edf_name"]
    )
    node.tracker.startRecording.assert_called_once_with(1, 0, 1, 0)
    node.tracker.stopRecording.assert_not_called()
    assert not (session_dir / "eyelink_received/last.edf").exists()

    assert call(node, False).success
    assert call(node, False).success
    matched(node, "rosbag2_recorder")
    node.tracker.stopRecording.assert_called_once()
    assert (
        session_dir / "eyelink_received/last.edf"
    ).read_bytes() == b"full recording"
    assert json.loads((session_dir / "eyelink_integrity.json").read_text())[
        "edf_saved"
    ]
    node._queue_csv_conversion.assert_called_once()
    assert not call(node, True).success


def test_failed_edf_transfer_survives_node_restart(capture):
    node, old = capture
    assert call(node, True).success
    name = node.tracker.openDataFile.call_args.args[0]
    node.tracker.receiveDataFile.side_effect = RuntimeError("transfer failed")
    assert not call(node, False).success
    assert (
        json.loads((old / "eyelink_integrity.json").read_text())[
            "tracker_edf_name"
        ]
        == name
    )
    # The next process has no in-memory error or active-session state.
    node._last_finalization_error = None
    node._active_session_dir = None
    node._finished_session_name = None
    assert not call(node, True).success  # Same session still protected.
    new = old.with_name("session_new")
    new.mkdir()
    latest = Path(node.session_bag_dir)
    latest.unlink()
    latest.symlink_to(new)
    assert call(node, True, name=new.name).success
    assert node.tracker.openDataFile.call_args.args[0] != name
    assert (old.parent / ".eyelink-edf-names" / name).is_file()


def test_live_gaze_neither_needs_nor_overwrites_edf(capture):
    node, session_dir = capture
    node.session_bag_dir = None
    matched(node, "gaze_viewer")
    node.tracker.startRecording.assert_called_once_with(0, 0, 1, 0)
    matched(node)
    assert not node._retrieving
    node.tracker.openDataFile.assert_not_called()
    node.tracker.receiveDataFile.assert_not_called()
    assert not (session_dir / "eyelink_integrity.json").exists()


def test_recording_takes_ownership_from_live_gaze(capture):
    node, _ = capture
    matched(node, "gaze_viewer")
    assert call(node, True).success
    assert [
        call.args for call in node.tracker.startRecording.call_args_list
    ] == [
        (0, 0, 1, 0),
        (1, 0, 1, 0),
    ]
    node.tracker.stopRecording.assert_called_once()
    node.tracker.receiveDataFile.assert_not_called()
    assert call(node, False).success
    node.tracker.receiveDataFile.assert_called_once()


def test_start_rejects_wrong_mount_or_existing_edf_before_touching_tracker(
    capture,
):
    node, session_dir = capture
    assert not call(node, True, name="session_other").success
    edf = session_dir / "eyelink_received/last.edf"
    edf.parent.mkdir()
    edf.write_bytes(b"keep me")
    assert not call(node, True).success
    assert edf.read_bytes() == b"keep me"
    assert node.tracker.mock_calls == []


def test_finalization_pins_session_even_if_latest_moves(capture):
    node, session_dir = capture
    assert call(node, True).success
    other = session_dir.with_name("session_other")
    other.mkdir()
    latest = Path(node.session_bag_dir)
    latest.unlink()
    latest.symlink_to(other)
    assert call(node, False).success
    assert (session_dir / "eyelink_received/last.edf").exists()
    assert not (other / "eyelink_received").exists()


def test_simulated_sample_can_be_serialized_to_ros_batch():
    settings = {
        "simulate_radius": 20.0,
        "simulate_rotations_per_second": 0.5,
        "simulate_missing_prob": 0.0,
        "simulate_saccate_prob": 0.0,
    }
    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(
            now=lambda: Time(nanoseconds=1_000_000)
        ),
        param=settings.__getitem__,
    )
    sample = eyelink.Eyelink.generate_simulated_msg(node, 0.0, 200.0)
    assert type(sample.left_pupil) is type(sample.right_pupil) is float
    assert serialize_message(EyelinkBatch(samples=[sample]))
