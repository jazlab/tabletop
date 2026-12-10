"""ROS2 node for Eyelink eye tracker integration.

This module provides a ROS2 node that interfaces with SR Research Eyelink
eye trackers for gaze tracking in behavioral experiments. It handles:

- Communication with the Eyelink host PC over network
- Real-time sample streaming and recording
- Smooth pursuit detection for behavioral monitoring
- Optional gaze estimation using neural network models
- EDF file transfer and conversion to CSV

The node can operate in two modes:
- Real mode: Connects to actual Eyelink hardware via pylink
- Simulation mode: Generates synthetic gaze data for testing

Actions provided:
    ~/smooth_pursuit: Monitor and report smooth pursuit eye movements.

Topics published:
    ~/sample: Individual Eyelink sample messages (if not batched).
    ~/sample_array: Batched array of Eyelink samples (if batched mode).
    ~/ttl_input: Passive EyeLink input-port status during idle and retrieval.
    /predicted_markers: Gaze estimation predictions (if model enabled).

Services provided:
    ~/session_recording: Start or finalize a recorder-owned EDF capture.

Parameters:
    tracker_address: IP address of the Eyelink host PC.
    do_tracker_setup: Whether to run calibration on startup.
    sample_rate: Sampling rate in Hz (default: 1000).
    session_bag_dir: Directory for saving recorded data.
    smooth_pursuit.window: Time window for pursuit detection (seconds).
    smooth_pursuit.min_samples: Minimum samples for valid pursuit detection.
    gaze_estimation.enable: Enable neural network gaze estimation.
    gaze_estimation.config: Path to gaze model configuration YAML.
    simulate: Run in simulation mode without hardware (default: false).

Example:
    ros2 run tabletop_rig eyelink --ros-args -p simulate:=true
"""

import argparse
import base64
import json
import os
import tempfile
import threading
import time
from collections import deque
from copy import copy
from dataclasses import asdict, dataclass
from enum import Enum
from pathlib import Path
from typing import Any

import debugpy
import numpy as np
import pandas as pd
import rclpy
import rosbag2_py
import torch
import yaml
from geometry_msgs.msg import Point
from mocap4r2_msgs.msg import Marker, Markers
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action.server import (
    ActionServer,
    CancelResponse,
    GoalResponse,
    ServerGoalHandle,
)
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup,
    ReentrantCallbackGroup,
)
from rclpy.event_handler import (
    PublisherEventCallbacks,
    QoSPublisherMatchedInfo,
)
from rclpy.exceptions import InvalidHandle, ParameterNotDeclaredException
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from std_msgs.msg import UInt16
from std_srvs.srv import Trigger
from tabletop_interfaces.action import EyelinkSmoothPursuit
from tabletop_interfaces.msg import Eyelink as EyelinkMsg
from tabletop_interfaces.msg import EyelinkBatch as EyelinkBatchMsg
from tabletop_interfaces.srv import EyelinkSessionRecording

from tabletop_py.gaze.preprocess import (
    EYELINK_DATA_COLS,
    calculate_eyelink_speed,
    clean_eyelink_data,
    reindex_and_interpolate,
    smooth_eyelink_data,
)
from tabletop_py.gaze.utils import (
    configure_torch_dtype,
    init_model,
    load_model_weights,
)
from tabletop_py.utils.common import dict_update_recursive
from tabletop_rig.executors import ErrorHandlingMultiThreadedExecutor
from tabletop_rig.nodes.base import BaseNode
from tabletop_rig.utils.eyelink_csv import EyeLinkCSVWorker
from tabletop_rig.utils.recording_storage import validate_recording_environment
from tabletop_rig.utils.ros import seconds_from_ros_time

try:
    PYLINK_AVAILABLE = True
    from pylink import EyeLink as EyeLinkTracker
    from pylink.constants import MISSING_DATA, SAMPLE_TYPE
    from pylink.tracker import Sample, SampleData
except ImportError:
    PYLINK_AVAILABLE = False
    type EyelinkTracker = Any
    type Sample = Any
    type SampleData = Any
    MISSING_DATA = -32768
    SAMPLE_TYPE = 200


class DataFileReceiveError(Exception):
    """Raised when EDF file transfer from Eyelink PC fails."""


class DataFileConversionError(Exception):
    """Raised when EDF to CSV conversion fails."""


class EyeAvailable(Enum):
    """Eye availability status from the Eyelink tracker.

    Attributes:
        NO_EYE: No eye data available (error state).
        LEFT_EYE: Only left eye is being tracked.
        RIGHT_EYE: Only right eye is being tracked.
        BINOCULAR: Both eyes are being tracked.
    """

    NO_EYE = -1
    LEFT_EYE = 0
    RIGHT_EYE = 1
    BINOCULAR = 2


@dataclass
class EyelinkRetrievalStats:
    """Per-session counters for detecting loss in the online sample stream."""

    samples: int = 0
    tracker_gap_events: int = 0
    estimated_missing_samples: int = 0
    max_missing_samples: int = 0
    non_sample_items: int = 0
    invalid_sample_items: int = 0
    timestamp_discontinuities: int = 0
    batches: int = 0
    published_samples: int = 0
    partial_batches: int = 0
    _last_tracker_time_ms: int | None = None
    first_tracker_time_ms: int | None = None
    expected_period_ms: int | None = None

    def observe_sample(
        self, tracker_time_ms: int, expected_period_ms: int
    ) -> int:
        """Record one tracker timestamp and return estimated skipped samples."""
        missing = 0
        if self.samples == 0:
            self.first_tracker_time_ms = tracker_time_ms
            self.expected_period_ms = expected_period_ms
        if self._last_tracker_time_ms is not None:
            delta_ms = tracker_time_ms - self._last_tracker_time_ms
            if delta_ms <= 0:
                self.timestamp_discontinuities += 1
            elif delta_ms > expected_period_ms:
                missing = max(round(delta_ms / expected_period_ms) - 1, 0)
                if missing:
                    self.tracker_gap_events += 1
                    self.estimated_missing_samples += missing
                    self.max_missing_samples = max(
                        self.max_missing_samples, missing
                    )
        self._last_tracker_time_ms = tracker_time_ms
        self.samples += 1
        return missing


class EyelinkSampleBatcher:
    """Collect samples into bounded batches without inventing padding data."""

    def __init__(self, batch_size: int):
        if batch_size <= 0:
            raise ValueError("batch_size must be positive")
        self.batch_size = batch_size
        self._samples: list[EyelinkMsg] = []

    def __len__(self) -> int:
        return len(self._samples)

    def add(self, sample: EyelinkMsg) -> list[EyelinkMsg] | None:
        """Add a sample and return a full batch when one is ready."""
        self._samples.append(sample)
        if len(self._samples) < self.batch_size:
            return None
        batch = self._samples
        self._samples = []
        return batch

    def flush(self) -> list[EyelinkMsg]:
        """Return and clear the final partial batch."""
        batch = self._samples
        self._samples = []
        return batch


def drain_eyelink_buffer(tracker: Any) -> tuple[list[Any], int, int]:
    """Drain every currently buffered EyeLink sample in arrival order.

    Returns the samples, number of non-sample events, and number of malformed
    sample items. Unlike ``getNewestSample()``, this preserves samples that
    accumulated while the Python process was briefly descheduled.
    """
    samples: list[Any] = []
    non_sample_items = 0
    invalid_sample_items = 0
    while (data_type := tracker.getNextData()) != 0:
        if data_type != SAMPLE_TYPE:
            non_sample_items += 1
            continue
        sample = tracker.getFloatData()
        if sample is None or not isinstance(sample, Sample):  # type: ignore
            invalid_sample_items += 1
            continue
        samples.append(sample)
    return samples, non_sample_items, invalid_sample_items


def _reserve_tracker_edf(session: Path) -> str:
    """Reserve an 8-character EyeLink Host name across container restarts."""
    capture = session / "eyelink_capture.json"
    if capture.exists():
        raise RuntimeError(
            f"EyeLink capture already reserved; check {capture}"
        )
    registry = session.parent / ".eyelink-edf-names"
    registry.mkdir(exist_ok=True)
    while True:
        name = (
            "T" + base64.b32encode(os.urandom(5)).decode("ascii")[:7] + ".edf"
        )
        try:
            with (registry / name).open("x", encoding="utf-8") as marker:
                marker.write(session.name + "\n")
        except FileExistsError:
            continue
        break
    with capture.open("x", encoding="utf-8") as report:
        json.dump(
            {"tracker_edf_name": name, "session_id": session.name}, report
        )
        report.flush()
        os.fsync(report.fileno())
    return name


class EyelinkMessageQueue:
    """Thread-safe bounded queue for Eyelink sample messages.

    Provides a circular buffer for storing recent Eyelink samples,
    used by the smooth pursuit detection algorithm. Thread-safe for
    concurrent producer/consumer access.

    Attributes:
        queue: Bounded deque storing EyelinkMsg messages.
        lock: Threading lock for synchronization.
    """

    def __init__(self, maxlen: int):
        """Initialize the message queue.

        Args:
            maxlen: Maximum number of messages to store.
        """
        self.queue = deque[EyelinkMsg](maxlen=maxlen)
        self.lock = threading.Lock()

    def append(self, msg: EyelinkMsg) -> None:
        """Add a message to the queue (thread-safe).

        Args:
            msg: Eyelink sample message to add.
        """
        with self.lock:
            self.queue.append(msg)

    def to_list(self) -> list[EyelinkMsg]:
        """Get all messages as a list (thread-safe).

        Returns:
            List of all messages currently in the queue.
        """
        with self.lock:
            return list(self.queue)

    def clear(self) -> None:
        """Remove all messages from the queue (thread-safe)."""
        with self.lock:
            self.queue.clear()


class Eyelink(BaseNode):
    """ROS2 node for Eyelink eye tracker integration.

    Manages communication with the Eyelink host PC, streams gaze samples,
    detects smooth pursuit eye movements, and optionally runs neural
    network-based gaze estimation.

    The node supports both real hardware operation and simulation mode
    for testing without an Eyelink system.

    Attributes:
        simulate: Whether running in simulation mode.
        tracker: Connection to the Eyelink host PC (real mode only).
        message_queue: Recent samples for smooth pursuit detection.
        recording: Whether currently recording samples.
    """

    default_params = BaseNode.default_params | {
        "tracker_address": "192.168.13.30",
        "do_tracker_setup": True,
        "simulate": False,
        "simulate_radius": 1000,
        "simulate_rotations_per_second": 1.0,
        "simulate_missing_prob": 1e-3,
        "simulate_saccate_prob": 1e-4,
        "wait_for_data_timeout": 0.1,  # seconds
        "sample_rate": 1000,  # Hz
        "publish_batched": True,
        "publish_batch_size": 50,
        "publish_batch_max_latency": 0.01,  # seconds
        "ttl_status_rate": 10.0,  # Hz; change-driven edges publish immediately
        "ttl_idle_poll_rate": 100.0,  # Hz; disabled during sample retrieval
        "ttl_idle_button": 1,  # EyeLink Host button mapped to status pin 12
        "ttl_idle_value": 127,  # Parallel-port status byte while idle
        "ttl_asserted_value": 95,  # Status bit 5 active-low
        "link_sample_data": "LEFT,RIGHT,RAW,AREA,INPUT,STATUS",
        "file_sample_data": "LEFT,RIGHT,RAW,AREA,INPUT,STATUS",
        "file_event_filter": "null",
        "link_event_filter": "null",
        "file_event_data": "null",
        "link_event_data": "null",
        "edf2asc_extra_args": ["-s", "-input", "-nflags", "-y"],
        "session_bag_dir": os.path.join(os.environ["ROS_BAG_DIR"], "latest"),
        "smooth_pursuit.window": 0.1,  # seconds
        "smooth_pursuit.min_samples": 80,
        # "preprocess_overrides.clean.max_zscore": "null",
        # "preprocess_overrides.smooth.window": 0.05,  # seconds
        "gaze_estimation.enable": True,
        "gaze_estimation.frame_id": "optitrack",
        "gaze_estimation.device": "cpu",
        "gaze_estimation.compile": False,
        "gaze_estimation.config": "$TABLETOP_DIR/config/gaze_estimation.yaml",
        "gaze_estimation.freq": 100,  # Hz
        "gaze_estimation.window": 0.05,  # seconds
    }

    ###########################################################################
    # Initialization
    ###########################################################################

    def __init__(self):
        """Initialize the Eyelink node.

        Sets up the tracker connection (or simulation), sample queue,
        bag writer, gaze estimation model, and ROS interfaces.

        Raises:
            RuntimeError: If pylink not available and not in simulation mode.
        """
        super().__init__("eyelink")

        self.init_tracker()

        self.init_state()

        self.init_gaze_estimation()

        self.init_ros()

    def init_tracker(self) -> None:
        self.simulate = self.param("simulate")

        if not self.simulate:
            if not PYLINK_AVAILABLE:
                raise RuntimeError(
                    "pylink module not available, make sure the Eyelink and "
                    "Pylink libraries are installed or set simulate to true"
                )
            self.log("Pylink available, connecting to Eyelink machine")
            self.tracker = EyeLinkTracker(  # type: ignore
                self.param("tracker_address")
            )
            self.tracker.stopRecording()
            self._close_data_file(save=False)
            # Initialize current button-state updates without enabling pylink's
            # eight-event key/button queue. The idle TTL monitor reads the
            # state bit directly and therefore must not fill that queue.
            self.tracker.flushKeybuttons(0)
            self.log(
                "Initialized EyeLink idle TTL state monitoring without "
                "button-event queuing"
            )
        else:
            self.log("Simulating eyelink data...")

    def init_state(self) -> None:
        """Initialize sample retrieval infrastructure.
        Sets up the message queue for recent samples, threading primitives
        for the sample retrieval loop, and the recording state flag.
        """
        sample_rate = self.param("sample_rate")
        self.smooth_pursuit_window = self.param("smooth_pursuit.window")

        self.message_queue = EyelinkMessageQueue(
            maxlen=int(sample_rate * self.smooth_pursuit_window)
        )
        # self.tpe = concurrent.futures.ThreadPoolExecutor(max_workers=1)
        self.stop_sample_retrieval_event = threading.Event()
        self.stop_sample_retrieval_event.set()

        # Set by start_retrieval once hardware recording is confirmed active;
        # the retrieval loop waits on it before consuming live samples. Stale
        # tracker data is cleared before startRecording(). Cleared on stop.
        self._recording_active = threading.Event()

        self._goal_lock = threading.Lock()
        self._goal_ongoing = False

        self._retrieval_lock = threading.RLock()
        self._retrieving = False

        self._subscribers_lock = threading.Lock()
        self._has_subscribers = False

        self._active_session_dir: str | None = None
        self._finished_session_name: str | None = None
        self._last_retrieval_stats: EyelinkRetrievalStats | None = None
        self._last_finalization_error: str | None = None
        self._csv_worker: EyeLinkCSVWorker | None = None

        # The passive TTL topic never participates in subscriber-driven
        # retrieval. During idle it is fed by a low-rate button-state poll;
        # during retrieval the raw sample input field is authoritative.
        self._last_ttl_input: int | None = None
        self._last_ttl_publish_at = 0.0
        self._last_ttl_idle_poll_error_at = 0.0
        self._ttl_idle_poll_started = False

    def init_gaze_estimation(self) -> None:
        """Initialize the neural network gaze estimation model.

        Loads the model configuration and weights for real-time gaze
        prediction from raw eye position data.

        Raises:
            ValueError: If sample rate doesn't match model configuration.
        """
        path = os.path.expandvars(
            os.path.expanduser(self.param("gaze_estimation.config"))
        )
        with open(path, "r") as f:
            self.gaze_estimation_config = yaml.safe_load(f)

        sample_rate = self.param("sample_rate")
        eyelink_freq = self.gaze_estimation_config["eyelink_freq"]
        if sample_rate != eyelink_freq:
            raise ValueError(
                f"Sample rate ({sample_rate}) and gaze estimation eyelink frequency ({eyelink_freq}) must be the same"
            )

        self.preprocess_config = self.gaze_estimation_config["preprocess"][
            "eyelink"
        ]
        try:
            overrides = self.param("preprocess_overrides")
        except ParameterNotDeclaredException:
            pass
        else:
            self.preprocess_config = dict_update_recursive(
                self.preprocess_config, overrides
            )

        if self.param("gaze_estimation.enable"):
            weights_path = os.path.expandvars(
                os.path.expanduser(self.gaze_estimation_config["weights_path"])
            )
            if not os.path.exists(weights_path):
                self.log(
                    f"weights_path ({weights_path}) does not exist, "
                    f"skipping live gaze estimation initialization",
                    severity="WARN",
                )
                return

            device = self.param("gaze_estimation.device")
            if device is None:
                device = torch.device(
                    "cuda" if torch.cuda.is_available() else "cpu"
                )
            else:
                device = torch.device(device)

            self.log(f"Using device '{device}' for live gaze estimation")

            configure_torch_dtype()

            self.gaze_estimation_model = init_model(
                **self.gaze_estimation_config["model"]
            ).to(device)

            load_model_weights(
                self.gaze_estimation_model, weights_path, device
            )
            # self.gaze_estimation_model.compile(
            #     **self.gaze_estimation_config["compile"]
            # )
            self.gaze_estimation_model.eval()
            self.last_gaze_estimation_time = self.ros_time()

    def init_ros(self) -> None:
        """Initialize ROS2 interfaces.

        Creates services for recording control, the smooth pursuit action
        server, and optionally the gaze estimation publisher and timer.
        """
        self.ttl_input_publisher = self.create_publisher(
            UInt16, "~/ttl_input", 10
        )
        ttl_idle_poll_rate = float(self.param("ttl_idle_poll_rate"))
        ttl_idle_button = int(self.param("ttl_idle_button"))
        if ttl_idle_poll_rate <= 0:
            raise ValueError("ttl_idle_poll_rate must be positive")
        if not 1 <= ttl_idle_button <= 8:
            raise ValueError("ttl_idle_button must be between 1 and 8")
        self.ttl_idle_timer = self.create_timer(
            1.0 / ttl_idle_poll_rate,
            self._poll_idle_ttl_input,
            callback_group=ReentrantCallbackGroup(),
        )

        # The recorder opens and finalizes a named session independently of
        # DDS matched events. Keep the legacy trigger for live-only uses.
        self.session_recording_service = self.create_service(
            EyelinkSessionRecording,
            "~/session_recording",
            self.session_recording_callback,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.stop_recording_service = self.create_service(
            Trigger,
            "~/stop_recording",
            self.stop_recording_callback,
            callback_group=ReentrantCallbackGroup(),
        )

        event_callbacks = PublisherEventCallbacks(
            matched=self.sample_publisher_matched_callback
        )
        if self.param("publish_batched"):
            self.sample_publisher = self.create_publisher(
                EyelinkBatchMsg,
                "~/sample_array",
                10,
                callback_group=MutuallyExclusiveCallbackGroup(),
                event_callbacks=event_callbacks,
            )
        else:
            # qos = copy(QoSPresetProfiles.SENSOR_DATA.value)
            # qos.durability = QoSDurabilityPolicy.VOLATILE
            # qos.depth = 500
            self.sample_publisher = self.create_publisher(
                EyelinkMsg,
                "~/sample",
                500,
                callback_group=MutuallyExclusiveCallbackGroup(),
                event_callbacks=event_callbacks,
            )

        # Each entity gets its own MutuallyExclusiveCallbackGroup so the action
        # server, the sample publisher's matched-event handler, and the gaze
        # estimation timer can run concurrently on the multithreaded executor.
        # In particular the action callback sleeps in a loop while the sample
        # publisher keeps publishing; sharing one group would let the publish
        # callback deadlock behind the sleeping action callback.
        self.smooth_pursuit_server = ActionServer(
            self,
            EyelinkSmoothPursuit,
            "~/smooth_pursuit",
            self.smooth_pursuit_callback,
            cancel_callback=self.smooth_pursuit_cancel_callback,
            goal_callback=self.smooth_pursuit_goal_callback,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )

        if hasattr(self, "gaze_estimation_model"):
            self.gaze_estimation_publisher = self.create_publisher(
                Markers,
                "/predicted_markers",
                qos_profile=1000,
                callback_group=MutuallyExclusiveCallbackGroup(),
            )
            self.gaze_estimation_timer = self.create_timer(
                1 / self.param("gaze_estimation.freq"),
                self.gaze_estimation_callback,
                callback_group=MutuallyExclusiveCallbackGroup(),
                autostart=False,
            )

    @property
    def session_bag_dir(self) -> str | None:
        return self.param("session_bag_dir")

    def _validate_session_bag_dir(self, session_name: str) -> str:
        """Resolve and sanity-check the recorder-created session directory."""
        session_bag_dir = self.session_bag_dir
        if not session_bag_dir or not os.path.isdir(session_bag_dir):
            raise RuntimeError(
                f"EyeLink session directory is unavailable: {session_bag_dir!r}"
            )

        resolved = os.path.realpath(session_bag_dir)
        if os.path.basename(resolved) != session_name:
            raise RuntimeError(
                f"EyeLink session directory {resolved!r} does not match "
                f"recorder session {session_name!r}"
            )
        validate_recording_environment(resolved)

        try:
            link_age = time.time() - os.lstat(session_bag_dir).st_mtime
        except OSError as exc:
            raise RuntimeError(
                f"Cannot inspect EyeLink session directory {session_bag_dir}"
            ) from exc
        if link_age > 300:
            raise RuntimeError(
                f"EyeLink session link {session_bag_dir} is {link_age:.0f}s old. "
                "The EyeLink container probably still has a stale bag mount; "
                "recreate it with `docker compose up -d --force-recreate eyelink`."
            )
        return resolved

    @property
    def goal_ongoing(self) -> bool:
        with self._goal_lock:
            return self._goal_ongoing

    @property
    def has_subscribers(self) -> bool:
        with self._subscribers_lock:
            return self._has_subscribers

    ###########################################################################
    # Tracker utilities
    ###########################################################################

    def eye_available(self) -> EyeAvailable:
        """Get the eye available from the tracker.

        This function will return one of the following values:
        - LEFT_EYE: The left eye is available.
        - RIGHT_EYE: The right eye is available.
        - BINOCULAR: Both eyes are available.
        - NO_EYE: No eye is available.
        """
        if self.simulate:
            raise RuntimeError(
                "Simulating eyelink, cannot get eye availability"
            )

        return EyeAvailable(self.tracker.eyeAvailable())

    def eyelink_pc_setup(self) -> None:
        """Run interactive tracker setup/calibration on the Eyelink PC.

        Initiates the calibration procedure on the Eyelink host PC.
        This is a blocking call that waits until the operator presses
        ESC on the Eyelink PC to complete setup.

        Note:
            This blocks the Python process and won't respond to Ctrl+C.
            Must press ESC on the Eyelink PC to continue.

        Raises:
            RuntimeError: If called in simulation mode.
        """
        if self.simulate:
            raise RuntimeError("Simulating eyelink, cannot do tracker setup")

        self.log("Starting tracker setup on the Eyelink PC")
        try:
            self.tracker.doTrackerSetup()
        except RuntimeError as e:
            self.log(f"Error doing tracker setup: {e}", severity="WARN")
            self.tracker.exitCalibration()
        self.log("Eyelink PC tracker setup complete")

    def _open_bag_writer(self, session_bag_dir: str | None) -> None:
        """Initialize the rosbag writer for recording samples.

        Creates a bag writer in the session directory if configured.
        Samples are recorded in MCAP format for later analysis.

        Raises:
            ValueError: If session_bag_dir is set but not a valid directory.
        """
        self.log("Opening bag writer")
        if session_bag_dir is None:
            self.log(
                "No session bag directory provided, skipping bag writer",
                severity="WARN",
            )
            return

        if not os.path.isdir(session_bag_dir):
            raise ValueError(
                f"Session bag directory {session_bag_dir} is not a directory"
            )

        bag_dir = os.path.join(session_bag_dir, "eyelink")
        self.bag_writer = rosbag2_py.SequentialWriter()
        try:
            storage_options = rosbag2_py.StorageOptions(
                uri=bag_dir, storage_id="mcap"
            )
            converter_options = rosbag2_py.ConverterOptions("", "")
            self.bag_writer.open(storage_options, converter_options)
            self.bag_writer.create_topic(
                rosbag2_py.TopicMetadata(
                    id=0,
                    name="~/sample",
                    type="tabletop_interfaces/msg/Eyelink",
                    serialization_format="cdr",
                )
            )
        except:
            self._close_bag_writer()
            raise

    def _close_bag_writer(self) -> None:
        """Close the rosbag writer.

        Flushes and closes the rosbag2 writer if one exists.
        """
        self.log("Closing bag writer")
        if hasattr(self, "bag_writer"):
            self.bag_writer.close()
            del self.bag_writer

    def _open_data_file(self) -> None:
        """Open an EDF data file on the Eyelink host PC.

        Uses the session's reserved tracker filename (8-character EDF stem).
        Configures data collection parameters from node settings.
        """
        self.log("Opening data file")
        result = self.tracker.openDataFile(self._tracker_edf_name)
        if isinstance(result, int) and result != 0:
            raise RuntimeError(
                f"EyeLink Host failed to open {self._tracker_edf_name}: {result}"
            )
        self.tracker.sendCommand(
            "add_file_preamble_text 'RECORDED BY EyeLink ROS Node'"
        )
        self._configure_sample_data(save=True)

    def _configure_sample_data(self, *, save: bool) -> None:
        self.tracker.setPupilSizeDiameter("YES")
        for field in ("sample_data", "event_filter", "event_data"):
            for stream in ("file", "link") if save else ("link",):
                key = f"{stream}_{field}"
                value = self.param(key)
                if value is not None:
                    self.tracker.sendCommand(f"{key} = {value}")

    def _close_data_file(self, *, save: bool) -> str | None:
        """Close the EDF file and transfer to local machine.

        Stops recording, closes the file on the Eyelink PC, transfers
        it to the local session directory. CSV is derived separately, after
        capture finalization and bag closure.

        Raises:
            DataFileReceiveError: If file transfer fails.
        """
        self.log("Closing data file")
        self.tracker.setOfflineMode()
        self.tracker.closeDataFile()

        if not save:
            return None

        # Pin transfer/report paths to the session that began retrieval, not
        # the mutable latest symlink (also makes exported provenance stable).
        session_dir = (
            getattr(self, "_active_session_dir", None) or self.session_bag_dir
        )
        if session_dir is None or not os.path.exists(session_dir):
            self.log(
                f"session_bag_dir ({self.session_bag_dir}) not provided or "
                f"does not exist, skipping data file transfer",
                severity="WARN",
            )
            return None

        received_dir = os.path.join(session_dir, "eyelink_received")
        edf_path = os.path.join(received_dir, "last.edf")

        if os.path.exists(edf_path):
            raise DataFileReceiveError(
                f"{edf_path} already exists; refusing to overwrite saved EDF"
            )

        os.makedirs(received_dir, exist_ok=True)
        # A failed transfer must not leave a partial file named last.edf.
        try:
            with tempfile.TemporaryDirectory(
                prefix=".edf-transfer-", dir=received_dir
            ) as staging:
                temporary_path = os.path.join(staging, "last.edf")
                result = self.tracker.receiveDataFile(
                    getattr(self, "_tracker_edf_name", "last.edf"),
                    temporary_path,
                )
                if isinstance(result, int) and result < 0:
                    raise RuntimeError(f"EDF transfer returned {result}")
                size = os.path.getsize(temporary_path)
                if size == 0:
                    raise RuntimeError("EDF transfer produced an empty file")
                if isinstance(result, int) and result > 0 and result != size:
                    raise RuntimeError(
                        f"EDF transfer size mismatch: {result} reported, {size} saved"
                    )
                os.replace(temporary_path, edf_path)
        except Exception as e:
            raise DataFileReceiveError("Error receiving EDF file") from e

        self.log(f"Received EDF data file and saved to {edf_path}")
        return edf_path

    def _write_retrieval_report(
        self, edf_path: str | None, error: str | None = None
    ) -> bool:
        """Persist source-side counters beside the session bag."""
        if self._active_session_dir is None:
            return False

        stats = None
        if self._last_retrieval_stats is not None:
            stats = asdict(self._last_retrieval_stats)
            stats["last_tracker_time_ms"] = stats.pop(
                "_last_tracker_time_ms", None
            )
        report = {
            "status": "error" if error else "complete",
            "error": error,
            "edf_path": edf_path,
            "tracker_edf_name": getattr(self, "_tracker_edf_name", None),
            "edf_saved": bool(edf_path and os.path.isfile(edf_path)),
            "stats": stats,
            "csv_conversion_report": os.path.join(
                self._active_session_dir, "eyelink_conversion.json"
            ),
        }
        report_path = os.path.join(
            self._active_session_dir, "eyelink_integrity.json"
        )
        temporary_path = f"{report_path}.tmp"
        try:
            with open(temporary_path, "w", encoding="utf-8") as file:
                json.dump(report, file, indent=2, sort_keys=True)
                file.write("\n")
            os.replace(temporary_path, report_path)
            self.log(f"Wrote EyeLink integrity report: {report_path}")
            return True
        except OSError as exc:
            self.log(
                f"Could not write EyeLink integrity report: {exc}",
                severity="ERROR",
            )
            return False

    def _queue_csv_conversion(self, edf_path: str) -> None:
        """Keep derived-file work outside capture finalization and ROS callbacks."""
        if self._csv_worker is None:
            self._csv_worker = EyeLinkCSVWorker()
        self._csv_worker.submit(edf_path)
        self.log(
            f"Queued separate CSV conversion after bag closure: {edf_path}"
        )

    def _start_sample_retrieval_loop(self) -> None:
        """Start the background sample retrieval task.

        Launches the sample retrieval loop as an executor task
        that continuously reads samples from the tracker.
        """
        self.log("Starting sample retrieval loop")
        assert self.stop_sample_retrieval_event.is_set()
        assert not hasattr(self, "sample_retrieval_future"), (
            "Sample retrieval already running, may be in the process of stopping"
        )

        self.message_queue.clear()
        self._recording_active.clear()
        self._last_retrieval_stats = None
        self._last_finalization_error = None

        self.stop_sample_retrieval_event.clear()
        # self.sample_retrieval_future = self.tpe.submit(
        #     self.sample_retrieval_loop,
        #     stop_event=self.stop_sample_retrieval_event,
        # )
        if self.executor is None:
            raise RuntimeError("Executor for Eyelink node is not set")
        self.sample_retrieval_future = self.executor.create_task(
            self.sample_retrieval_loop
        )
        # self.sample_retrieval_future.add_done_callback(
        #     lambda _: self._wake_executor()
        # )

    def _stop_sample_retrieval_loop(self) -> None:
        """Stop the background sample retrieval task.

        Signals the retrieval loop to stop and waits for completion.
        """
        self.log("Stopping sample retrieval loop")
        self.stop_sample_retrieval_event.set()
        self._recording_active.clear()
        if hasattr(self, "sample_retrieval_future"):
            future = self.sample_retrieval_future
            deadline = time.monotonic() + 10.0
            # rclpy.Future.result() is nonblocking even while a task is pending.
            # Do not acknowledge finalization before the final batch is flushed.
            while not future.done():
                if future.cancelled() or time.monotonic() >= deadline:
                    raise RuntimeError(
                        "EyeLink sample drain did not complete within 10 seconds"
                    )
                time.sleep(0.001)
            future.result()
            del self.sample_retrieval_future

    def start_retrieval(self, session_dir: str | None = None) -> None:
        """Start recording eye-gaze samples from the Eyelink tracker.

        Starts the sample loop, hardware retrieval and gaze estimation.
        Only recorder-owned retrieval (session_dir set) opens an EDF.

        Raises:
            RuntimeError: If recording fails to start or eye availability
                is not binocular.
        """
        with self._retrieval_lock:
            self.log("Starting sample retrieval")

            if self._retrieving:
                self.log(
                    "Sample retrieval ongoing, skipping sample retrieval start",
                    severity="WARN",
                )
                return

            if self._last_finalization_error is not None:
                raise RuntimeError(
                    "Previous EyeLink capture was not finalized; refusing to "
                    "start a new recording and overwrite the tracker EDF: "
                    f"{self._last_finalization_error}"
                )

            if not self.simulate and session_dir is not None:
                # Reserve durably before asking the Host PC to open a file.
                # A fresh process opening a different session cannot overwrite
                # a previous session's untransferred EDF.
                self._tracker_edf_name = _reserve_tracker_edf(
                    Path(session_dir)
                )
            try:
                if not self.simulate:
                    if session_dir is not None:
                        self._open_data_file()
                    else:
                        self._configure_sample_data(save=False)
                    # Clear stale data before recording; clearing afterward can
                    # discard valid samples from the new session.
                    self.tracker.resetData()
                # Start the retrieval loop; it waits for recording to be active.
                self._start_sample_retrieval_loop()
                try:
                    if self.simulate:
                        self.log(
                            "Simulating eyelink, skipping recording start",
                            severity="WARN",
                        )
                    else:
                        self.log("Starting recording")
                        self.tracker.setOfflineMode()
                        if (
                            ret := self.tracker.startRecording(
                                int(session_dir is not None), 0, 1, 0
                            )
                        ) != 0:
                            raise RuntimeError(
                                f"Eyelink start recording failed with error code: {ret}"
                            )
                        # pylink.beginRealTimeMode(100)  # pyright: ignore[reportPossiblyUnboundVariable]
                        # if self.tracker.getSampleRate() != self.param(
                        #     "sample_rate"
                        # ):
                        #     self.log(
                        #         f"Tracker sample rate ({self.tracker.getSampleRate()}) "
                        #             f"does not equal expected sample rate ({self.param('sample_rate')})", sev
                        #     )
                        # self.tracker.sendMessage("SYNCTIME")
                        self.tracker.sendMessage("SYNCTIME")
                        eye_available = self.eye_available()
                        if eye_available != EyeAvailable.BINOCULAR:
                            raise RuntimeError(
                                f"Only binocular mode is supported, got {eye_available}"
                            )
                except Exception:
                    self._stop_sample_retrieval_loop()
                    raise

                # Recording (or simulation) is up: release the retrieval loop.
                self._recording_active.set()
            except Exception:
                # startRecording() succeeded before the inner failure, so stop it
                # here to stay symmetric with stop_retrieval's cleanup.
                if not self.simulate:
                    self.tracker.stopRecording()
                    if session_dir is not None:
                        self._close_data_file(save=False)
                    else:
                        self.tracker.setOfflineMode()
                raise

            # Start gaze_estimation_timer
            if hasattr(self, "gaze_estimation_timer"):
                self.gaze_estimation_timer.reset()

            self._active_session_dir = session_dir
            self._retrieving = True

    def stop_retrieval(self, force: bool = False) -> bool:
        """Stop recording eye-gaze samples and close the data file.

        Halts the sample retrieval loop and closes the EDF file on the
        Eyelink PC, transferring it to local storage if successful.
        Can be forced to stop even if goals or subscribers are active.

        Args:
            force: If True, stop retrieval even if goals or subscribers
                are active. If False, skip stopping if still needed.
        """
        with self._retrieval_lock:
            self.log("Stopping sample retrieval")
            if not self._retrieving:
                self.log(
                    "Not retrieving, skipping sample retrieval stop",
                    severity="WARN",
                )
                return self._last_finalization_error is None

            session_dir = self._active_session_dir
            if not force and (
                session_dir is not None
                or self.goal_ongoing
                or self.has_subscribers
            ):
                self.log(
                    "Retrieval still needed, can't stop yet",
                    severity="WARN",
                )
                return False

            # Stop gaze_estimation_timer
            if hasattr(self, "gaze_estimation_timer"):
                try:
                    self.gaze_estimation_timer.cancel()
                except InvalidHandle:
                    pass

            # Stop sample retrieval before stopping recording
            try:
                self._stop_sample_retrieval_loop()
            except Exception as exc:
                self._last_finalization_error = f"Sample drain failed: {exc}"
                if session_dir is not None:
                    self._write_retrieval_report(
                        None, self._last_finalization_error
                    )
                self.log(self._last_finalization_error, severity="ERROR")
                # Keep the retrieval state/future for a subsequent stop attempt;
                # never start a second retrieval loop over an unconfirmed drain.
                return False

            edf_path = None
            report_error = None
            if self.simulate:
                self.log(
                    "Simulating eyelink, skipping recording stop",
                    severity="WARN",
                )
            else:
                try:
                    self.tracker.stopRecording()
                    if session_dir is not None:
                        edf_path = self._close_data_file(save=True)
                        if edf_path is None:
                            raise DataFileReceiveError(
                                "EDF was not saved to a session directory"
                            )
                    else:
                        self.tracker.setOfflineMode()
                except Exception as e:
                    report_error = f"{type(e).__name__}: {e}"
                    self.log(
                        f"Error processing datafile: {report_error}",
                        severity="ERROR",
                    )
                if (
                    session_dir is not None
                    and not self._write_retrieval_report(
                        edf_path, report_error
                    )
                ):
                    report_error = (
                        report_error
                        or "Could not persist EyeLink integrity report"
                    )

            self._retrieving = False
            self._last_finalization_error = report_error
            if session_dir is not None and report_error is None:
                self._finished_session_name = os.path.basename(session_dir)
                self._active_session_dir = None
            if edf_path and report_error is None:
                try:
                    self._queue_csv_conversion(edf_path)
                except Exception as exc:
                    # Capture finalization already succeeded. A derived-file
                    # scheduling failure must not masquerade as EDF/data loss.
                    self.log(
                        f"EDF saved; could not queue CSV conversion: {exc}",
                        severity="ERROR",
                    )
            return report_error is None

    def _start_session_recording(self, name: str) -> None:
        if self._last_finalization_error is not None:
            raise RuntimeError(
                "Previous EyeLink capture was not finalized; preserve "
                f"the tracker EDF: {self._last_finalization_error}"
            )
        if self._active_session_dir is not None:
            return  # A repeated start for the same session is idempotent.
        session_dir = (
            name if self.simulate else self._validate_session_bag_dir(name)
        )
        if self._finished_session_name == name or (
            not self.simulate
            and os.path.exists(
                os.path.join(session_dir, "eyelink_received", "last.edf")
            )
        ):
            raise RuntimeError(f"EyeLink session {name} was already finalized")
        if self._retrieving and not self.stop_retrieval(force=True):
            raise RuntimeError(self._last_finalization_error)
        self.start_retrieval(session_dir)

    def session_recording_callback(
        self,
        request: EyelinkSessionRecording.Request,
        response: EyelinkSessionRecording.Response,
    ) -> EyelinkSessionRecording.Response:
        """Start or finalize only the recorder-owned session named in the request."""
        name = request.session_name
        try:
            if (
                not name.startswith("session_")
                or os.path.basename(name) != name
            ):
                raise ValueError(
                    "Expected a recorder-created EyeLink session name"
                )
            with self._retrieval_lock:
                active = self._active_session_dir
                if active is not None and os.path.basename(active) != name:
                    raise RuntimeError(
                        f"EyeLink is owned by another session: {active}"
                    )
                if request.start:
                    self._start_session_recording(name)
                    response.success = True
                    response.message = f"EyeLink recording started for {name}"
                elif active is not None:
                    response.success = self.stop_retrieval(force=True)
                    if not response.success:
                        response.message = (
                            "EyeLink finalization failed: "
                            f"{self._last_finalization_error}"
                        )
                    elif self.simulate:
                        response.message = "Simulated EyeLink samples drained"
                    else:
                        response.message = "EyeLink samples drained and EDF/integrity report saved; CSV is separate"
                elif self._finished_session_name == name:
                    response.success = True
                    response.message = (
                        f"EyeLink session {name} already finalized"
                    )
                else:
                    raise RuntimeError(f"No EyeLink recording for {name}")
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            self.log(response.message, severity="ERROR")
        return response

    def stop_recording_callback(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Legacy stop for standalone live retrieval only."""
        try:
            with self._retrieval_lock:
                if self._active_session_dir is not None:
                    raise RuntimeError(
                        "Use the named session service to finalize a recording"
                    )
                response.success = self.stop_retrieval(force=True)
                response.message = (
                    "EyeLink live retrieval stopped"
                    if response.success
                    else f"EyeLink live retrieval stop failed: {self._last_finalization_error}"
                )
        except Exception as exc:
            response.success = False
            response.message = f"EyeLink finalization failed: {exc}"
            self.log(response.message, severity="ERROR")
        return response

    ###########################################################################
    # Sample retrieval
    ###########################################################################

    def sample_to_msg(self, sample: Sample, timestamp: Time) -> EyelinkMsg:
        """Convert an Eyelink sample to a ROS message.

        Extracts raw pupil positions and sizes from both eyes
        and packages them into an EyelinkMsg.

        Args:
            sample: The pylink Sample object from the tracker.
            timestamp: ROS timestamp for the message header.

        Returns:
            Populated EyelinkMsg with eye position data.

        Raises:
            RuntimeError: If left or right eye sample is None.
        """
        # self.log("Getting valid eye data", severity="DEBUG")

        left_sample: SampleData | None = sample.getLeftEye()
        right_sample: SampleData | None = sample.getRightEye()

        if left_sample is None:
            raise RuntimeError("Left eye sample is None")
        if right_sample is None:
            raise RuntimeError("Right eye sample is None")

        msg = EyelinkMsg()
        msg.header.stamp = timestamp.to_msg()
        msg.eyelink_time_ms = int(sample.getTime())
        msg.input = sample.getInput()

        msg.left_x, msg.left_y = left_sample.getRawPupil()
        msg.left_pupil = left_sample.getPupilSize()

        msg.right_x, msg.right_y = right_sample.getRawPupil()
        msg.right_pupil = right_sample.getPupilSize()

        return msg

    def generate_simulated_msg(
        self, min_pos: float, max_pos: float
    ) -> EyelinkMsg:
        """Generate a synthetic Eyelink sample for simulation mode.

        Creates realistic circular eye movement patterns with occasional
        missing data and saccades to test the processing pipeline.

        Args:
            min_pos: Minimum eye position value.
            max_pos: Maximum eye position value.

        Returns:
            Simulated EyelinkMsg with synthetic eye data.
        """
        msg = EyelinkMsg()
        now = self.get_clock().now()
        msg.header.stamp = now.to_msg()
        t = seconds_from_ros_time(now)
        msg.eyelink_time_ms = int(t * 1e3)

        center = np.mean([min_pos, max_pos])
        radius = self.param("simulate_radius")
        rps = self.param("simulate_rotations_per_second")
        t = np.full(4, t, dtype=np.float64)
        phi = np.array([0, np.pi / 2, 0, np.pi / 2])
        pos = np.sin(2 * np.pi * t * rps + phi) * radius + center
        pos = np.round(np.clip(pos, min_pos, max_pos))

        p_missing = self.param("simulate_missing_prob")
        p_saccate = self.param("simulate_saccate_prob")
        p_normal = 1 - (p_missing + p_saccate)

        mask = np.random.choice(
            [0, 1, 2], size=4, p=[p_normal, p_missing, p_saccate]
        )
        masked_pos = (
            (mask == 0) * pos
            + (mask == 1) * MISSING_DATA
            + (mask == 2) * min_pos
        )

        msg.left_x, msg.left_y, msg.right_x, msg.right_y = map(
            float, masked_pos
        )
        msg.left_pupil = float(
            np.random.choice(
                [5000, MISSING_DATA], p=[p_normal + p_saccate, p_missing]
            )
        )
        msg.right_pupil = float(
            np.random.choice(
                [5000, MISSING_DATA], p=[p_normal + p_saccate, p_missing]
            )
        )
        # Match the real rig's active-low sync input on parallel-port status
        # pin 12 (status bit 5): 127 idle, 95 asserted.
        msg.input = int(np.random.choice([127, 95]))

        return msg

    def _publish_ttl_input(self, msg: EyelinkMsg) -> None:
        """Publish input changes plus a bounded heartbeat during retrieval.

        This publisher has no matched-event callback, so dashboard subscribers
        cannot start EyeLink recording.
        """
        self._publish_ttl_value(int(msg.input))

    def _publish_ttl_value(self, value: int) -> None:
        """Publish one raw-equivalent parallel-port value."""
        now = time.monotonic()
        rate = max(float(self.param("ttl_status_rate")), 0.1)
        if (
            value == self._last_ttl_input
            and now - self._last_ttl_publish_at < 1.0 / rate
        ):
            return
        self.ttl_input_publisher.publish(UInt16(data=value))
        self._last_ttl_input = value
        self._last_ttl_publish_at = now

    def _poll_idle_ttl_input(self) -> None:
        """Publish the mapped EyeLink button state while retrieval is idle.

        ``flushKeybuttons(0)`` in :meth:`init_tracker` enables current-state
        updates without queuing key/button events. Polling is suspended for the
        entire recording/retrieval transition and while retrieval is active.
        """
        if self.simulate or self._recording_active.is_set():
            return
        if not self._ttl_idle_poll_started:
            rate = float(self.param("ttl_idle_poll_rate"))
            self.log(f"EyeLink idle TTL polling active at {rate:g} Hz")
            self._ttl_idle_poll_started = True
        if not self._retrieval_lock.acquire(blocking=False):
            return
        try:
            if self._retrieving or self._recording_active.is_set():
                return
            button_states = int(self.tracker.getButtonStates())
        except Exception as exc:
            now = time.monotonic()
            if now - self._last_ttl_idle_poll_error_at >= 5.0:
                self.log(
                    f"Could not poll idle EyeLink TTL state: {exc}",
                    severity="WARN",
                )
                self._last_ttl_idle_poll_error_at = now
            return
        finally:
            self._retrieval_lock.release()

        button = int(self.param("ttl_idle_button"))
        asserted = bool(button_states & (1 << (button - 1)))
        value = int(
            self.param("ttl_asserted_value" if asserted else "ttl_idle_value")
        )
        self._publish_ttl_value(value)

    def sample_retrieval_loop(self) -> None:
        """Retrieve every buffered tracker sample and publish ordered batches."""
        self.log("Entered sample retrieval loop")
        wait_for_data_timeout_ms = int(
            self.param("wait_for_data_timeout") * 1e3
        )
        sample_rate = int(self.param("sample_rate"))
        period = 1 / sample_rate
        expected_period_ms = max(round(period * 1e3), 1)
        publish_batched: bool = self.param("publish_batched")
        batcher = EyelinkSampleBatcher(int(self.param("publish_batch_size")))
        batch_max_latency = float(self.param("publish_batch_max_latency"))
        if batch_max_latency <= 0:
            raise ValueError("publish_batch_max_latency must be positive")
        stats = EyelinkRetrievalStats()

        min_pos = self.preprocess_config["clean"]["min_eye_pos"]
        max_pos = self.preprocess_config["clean"]["max_eye_pos"]
        last_ros_time_ns: int | None = None
        last_ros_tracker_time_ms: int | None = None
        batch_started_monotonic: float | None = None

        def publish_batch(
            samples: list[EyelinkMsg], *, partial: bool = False
        ) -> None:
            if not samples:
                return
            array_msg = EyelinkBatchMsg()
            array_msg.samples = samples
            try:
                self.sample_publisher.publish(array_msg)
            except (InvalidHandle, RCLError):
                # ROS may already be invalid during process-level shutdown.
                return
            stats.batches += 1
            stats.published_samples += len(samples)
            if partial:
                stats.partial_batches += 1

        def publish_sample(msg: EyelinkMsg) -> None:
            nonlocal batch_started_monotonic
            self.message_queue.append(msg)
            self._publish_ttl_input(msg)
            if not self.has_subscribers:
                return
            if not publish_batched:
                self.sample_publisher.publish(msg)
                return
            if len(batcher) == 0:
                batch_started_monotonic = time.monotonic()
            batch = batcher.add(msg)
            if batch is not None:
                publish_batch(batch)
                batch_started_monotonic = None

        def flush_batch_if_due(*, force: bool = False) -> None:
            nonlocal batch_started_monotonic
            if batch_started_monotonic is None:
                return
            if (
                not force
                and time.monotonic() - batch_started_monotonic
                < batch_max_latency
            ):
                return
            batch = batcher.flush()
            batch_started_monotonic = None
            if batch:
                publish_batch(batch, partial=len(batch) < batcher.batch_size)

        def process_tracker_samples(samples: list[Any]) -> None:
            nonlocal last_ros_time_ns, last_ros_tracker_time_ms
            if not samples:
                return

            # Anchor the newest buffered sample to the current ROS time, then
            # reconstruct timestamps for older samples from EyeLink's own clock.
            # This preserves 1 kHz spacing when a scheduling pause creates a
            # multi-sample backlog.
            anchor = self.get_clock().now()
            newest_tracker_time_ms = int(samples[-1].getTime())
            for sample in samples:
                tracker_time_ms = int(sample.getTime())
                missing = stats.observe_sample(
                    tracker_time_ms, expected_period_ms
                )
                if missing:
                    self.log(
                        "EyeLink tracker timestamp gap detected: "
                        f"missing={missing}, "
                        f"session_missing={stats.estimated_missing_samples}",
                        severity="WARN",
                        throttle_duration_sec=5,
                    )

                age_ms = max(newest_tracker_time_ms - tracker_time_ms, 0)
                timestamp_ns = anchor.nanoseconds - age_ms * 1_000_000
                if (
                    last_ros_time_ns is not None
                    and timestamp_ns <= last_ros_time_ns
                ):
                    tracker_delta_ms = expected_period_ms
                    if last_ros_tracker_time_ms is not None:
                        tracker_delta_ms = max(
                            tracker_time_ms - last_ros_tracker_time_ms,
                            expected_period_ms,
                        )
                    timestamp_ns = (
                        last_ros_time_ns + tracker_delta_ms * 1_000_000
                    )
                timestamp = Time(
                    nanoseconds=timestamp_ns,
                    clock_type=anchor.clock_type,
                )
                last_ros_time_ns = timestamp_ns
                last_ros_tracker_time_ms = tracker_time_ms

                try:
                    msg = self.sample_to_msg(sample, timestamp)
                except RuntimeError as e:
                    stats.invalid_sample_items += 1
                    self.log(
                        f"Invalid EyeLink sample: {e}",
                        severity="WARN",
                        throttle_duration_sec=1,
                    )
                    continue
                publish_sample(msg)

        def drain_available_samples() -> None:
            samples, non_samples, invalid_samples = drain_eyelink_buffer(
                self.tracker
            )
            stats.non_sample_items += non_samples
            stats.invalid_sample_items += invalid_samples
            process_tracker_samples(samples)

        # The buffer was cleared before startRecording(). Wait until recording
        # is active so this loop cannot consume or generate pre-session samples.
        while not self._recording_active.wait(timeout=period):
            if self.stop_sample_retrieval_event.is_set():
                break

        def report_source_loss() -> None:
            self.log(
                f"[EYELINK_SOURCE] received={stats.samples} "
                f"missing={stats.estimated_missing_samples} "
                f"discontinuities={stats.timestamp_discontinuities}"
            )

        next_source_report = time.monotonic()
        while not self.stop_sample_retrieval_event.is_set():
            now = time.monotonic()
            if now >= next_source_report:
                report_source_loss()
                next_source_report = now + 1.0
            if self.simulate:
                start_time = self.ros_time()
                msg = self.generate_simulated_msg(min_pos, max_pos)
                stats.samples += 1
                publish_sample(msg)
                taken = self.ros_time() - start_time
                if taken < period:
                    self.stop_sample_retrieval_event.wait(period - taken)
                else:
                    self.log(
                        "Simulated EyeLink retrieval took longer than expected "
                        f"period: {taken:.4f}s > {period:.4f}s",
                        severity="WARN",
                        throttle_duration_sec=1,
                    )
                flush_batch_if_due()
                continue

            try:
                self.tracker.waitForData(wait_for_data_timeout_ms, 1, 0)
            except RuntimeError as e:
                if self.stop_sample_retrieval_event.is_set():
                    break
                self.log(
                    f"No data from tracker with error: {e}",
                    severity="WARN",
                    throttle_duration_sec=1,
                )
                flush_batch_if_due()
                continue
            drain_available_samples()
            flush_batch_if_due()

        # Capture anything already delivered to the link buffer before the stop
        # request, then publish the final real-only partial sequence.
        if not self.simulate:
            drain_available_samples()
        flush_batch_if_due(force=True)
        report_source_loss()

        severity = (
            "WARN"
            if stats.estimated_missing_samples
            or stats.invalid_sample_items
            or stats.timestamp_discontinuities
            else "INFO"
        )
        self.log(
            "EyeLink retrieval summary: "
            f"samples={stats.samples}, published_samples={stats.published_samples}, batches={stats.batches}, "
            f"partial_batches={stats.partial_batches}, "
            f"tracker_gap_events={stats.tracker_gap_events}, "
            f"estimated_missing={stats.estimated_missing_samples}, "
            f"max_missing={stats.max_missing_samples}, "
            f"non_sample_items={stats.non_sample_items}, "
            f"invalid_samples={stats.invalid_sample_items}, "
            f"timestamp_discontinuities={stats.timestamp_discontinuities}",
            severity=severity,
        )
        self._last_retrieval_stats = stats

    ###########################################################################
    # Smooth pursuit
    ###########################################################################

    def _df_from_messages(self, msgs: list[EyelinkMsg]) -> pd.DataFrame:
        """Convert Eyelink messages to a DataFrame for analysis.

        Args:
            msgs: List of Eyelink sample messages.

        Returns:
            DataFrame with columns: time, left_x, left_y, right_x, right_y.
        """
        return pd.DataFrame(
            (
                (
                    seconds_from_ros_time(msg.header.stamp),
                    msg.left_x,
                    msg.left_y,
                    msg.right_x,
                    msg.right_y,
                )
                for msg in msgs
            ),
            columns=["time", *EYELINK_DATA_COLS],  # type: ignore
        ).astype(float)

    def get_smooth_pursuit(self) -> bool:
        """Check if the monkey is smoothly pursuing.

        This function will check if the monkey is smoothly pursuing by
        checking if the speed of the left and right eyes is within the range
        provided by the min_speed and max_speed parameters.
        This is motivated by the fact that the eye can only move smoothly if it
        is following a smoothly moving object. Thus, if the speed of the eyes
        is below the minimum speed, we assume that the monkey is fixating on a
        static object. If the speed of the eyes is above the maximum speed, we
        assume that the monkey is saccading between objects. In either case, we
        assume that the monkey is not smoothly pursuing the desired target,
        which should be moving smoothly.

        Returns:
            True if the monkey is smoothly pursuing, False otherwise.
        """
        window = self.param("smooth_pursuit.window")
        min_samples = self.param("smooth_pursuit.min_samples")
        freq = self.param("sample_rate")

        msgs = self.message_queue.to_list()
        start_time = self.ros_time()
        if len(msgs) < min_samples:
            self.log(
                f"Not enough samples in queue (min: {min_samples}, got: {len(msgs)})",
                severity="WARN",
            )
            return False

        # Convert messages to dataframe and filter out old samples
        df = self._df_from_messages(msgs)
        df = df[df["time"] > (start_time - window)]
        if df.shape[0] < min_samples:
            self.log(
                f"Not enough recent samples (min: {min_samples}, got: {df.shape[0]})",
                severity="WARN",
            )
            return False

        # Remove rows with missing data from the arrays
        df = clean_eyelink_data(df, **self.preprocess_config["clean"])

        # Check if there are enough samples for meaningful smooth pursuit
        # extraction
        if df.shape[0] < min_samples:
            self.log(
                f"Not enough valid samples (min: {min_samples}, got: {df.shape[0]})",
                severity="WARN",
            )
            return False

        steady_idx = np.arange(df["time"].min(), df["time"].max(), 1 / freq)

        df = reindex_and_interpolate(
            df,
            steady_idx,
            on="time",
            **self.preprocess_config["reindex_and_interpolate"],
        )
        num_na = df.isna().any(axis=1).sum()
        if num_na > 0:
            self.log(
                f"{num_na} NaN values in dataframe after reindexing and interpolating",
                severity="WARN",
            )
            return False

        smooth_config = copy(self.preprocess_config["smooth"])
        smooth_config["window"] = min(
            smooth_config["window"], df["time"].max() - df["time"].min()
        )
        df = smooth_eyelink_data(df, freq=freq, **smooth_config)

        num_na = df.isna().any(axis=1).sum()
        df = df.dropna()

        # Ensure that smooth pursuit is occuring by checking if the speeds of
        # the left and right eyes are below a threshold
        speed_df = calculate_eyelink_speed(df)
        min_speed = self.preprocess_config["filter_by_speed"]["min_speed"]
        max_speed = self.preprocess_config["filter_by_speed"]["max_speed"]
        min_speed_calculated = speed_df.min(axis=None)
        max_speed_calculated = speed_df.max(axis=None)

        too_slow = min_speed_calculated < min_speed
        too_fast = max_speed_calculated > max_speed
        is_smoothly_pursuing = not (too_slow or too_fast)

        if is_smoothly_pursuing:
            self.log("Monkey is smoothly pursuing!")
        else:
            if too_slow:
                self.log(
                    f"Monkey is too slow: {min_speed_calculated} < {min_speed}"
                )

            if too_fast:
                self.log(
                    f"Monkey is too fast: {max_speed_calculated} > {max_speed}"
                )

        # Log the smooth pursuit status and statistics about the eye speed data
        # if self.get_logger().get_effective_level() <= logging.DEBUG:
        self.log(
            f"Time taken: {self.ros_time() - start_time}", severity="DEBUG"
        )

        return is_smoothly_pursuing

    ###########################################################################
    # ROS callbacks
    ###########################################################################

    def sample_publisher_matched_callback(self, info: QoSPublisherMatchedInfo):
        """Handle sample publisher subscription changes.

        Subscribers can start live-only retrieval; subscriber counts do not
        start or stop a named recording.

        Args:
            info: QoS event containing subscriber count.
        """
        with self._subscribers_lock:
            self._has_subscribers = info.current_count != 0
        with self._retrieval_lock:
            if (
                self._active_session_dir is not None
                or self._last_finalization_error is not None
            ):
                return
            if self.has_subscribers:
                endpoints = self.get_subscriptions_info_by_topic(
                    self.sample_publisher.topic_name
                )
                # The recorder owns its own start. Do not start standalone
                # streaming into a bag that is starting up or closing.
                if endpoints and not any(
                    "rosbag2_recorder" in endpoint.node_name
                    or endpoint.node_name == "robot_recording_preflight"
                    for endpoint in endpoints
                ):
                    self.start_retrieval()
            elif self._retrieving:
                self.stop_retrieval()

    def smooth_pursuit_goal_callback(self, _: Any) -> GoalResponse:
        """Handle incoming smooth pursuit action goals.

        Rejects if another goal is already in progress.

        Args:
            _: Unused goal request.

        Returns:
            GoalResponse.ACCEPT or GoalResponse.REJECT.
        """
        with self._goal_lock:
            if self._goal_ongoing:
                self.log(
                    "Cannot accept new goal, previous goal not finished",
                    severity="WARN",
                )
                return GoalResponse.REJECT
            else:
                self._goal_ongoing = True
                return GoalResponse.ACCEPT

    def smooth_pursuit_cancel_callback(self, _: Any) -> CancelResponse:
        """Handle smooth pursuit action cancellation requests.

        Args:
            _: Unused cancel request.

        Returns:
            CancelResponse.ACCEPT or CancelResponse.REJECT.
        """
        with self._goal_lock:
            if self._goal_ongoing:
                return CancelResponse.ACCEPT
            else:
                self.log(
                    "Cannot cancel goal, no goal in progress",
                    severity="WARN",
                )
                return CancelResponse.REJECT

    def smooth_pursuit_callback(
        self, goal_handle: ServerGoalHandle
    ) -> EyelinkSmoothPursuit.Result:
        """Execute smooth pursuit monitoring action.

        Periodically checks for smooth pursuit and publishes feedback
        until cancelled.

        Args:
            goal_handle: The action goal handle.

        Returns:
            Empty result (action typically cancelled by client).
        """
        try:
            self.log("Starting smooth pursuit")
            self.start_retrieval()
            window = self.param("smooth_pursuit.window")
            last_smooth_pursuit = False

            while (
                goal_handle.is_active
                and not goal_handle.is_cancel_requested
                and rclpy.ok()  # type: ignore
            ):
                start_time = self.ros_time()
                smooth_pursuit = self.get_smooth_pursuit()

                goal_handle.publish_feedback(
                    EyelinkSmoothPursuit.Feedback(
                        is_smoothly_pursuing=smooth_pursuit
                    )
                )

                if smooth_pursuit != last_smooth_pursuit:
                    self.log(
                        f"Smooth pursuit {'started' if smooth_pursuit else 'ended'}",
                        severity="INFO",
                    )
                    last_smooth_pursuit = smooth_pursuit

                taken = self.ros_time() - start_time
                if taken < window:
                    self.ros_sleep(window - taken)
                else:
                    self.log(
                        f"Smooth pursuit loop took longer than window: {taken:.4f}s > {window:.4f}s",
                        severity="WARN",
                    )
                    self.ros_sleep(0)
        except Exception:
            goal_handle.abort()
            raise
        else:
            if goal_handle.is_active and goal_handle.is_cancel_requested:
                self.log("Goal canceled")
                goal_handle.canceled()
            return EyelinkSmoothPursuit.Result()
        finally:
            with self._goal_lock:
                self._goal_ongoing = False
            self.stop_retrieval()

    def gaze_estimation_callback(self) -> None:
        """Publish gaze estimation predictions.

        Runs the neural network model on the latest valid sample
        and publishes the predicted 3D gaze point as a Marker.
        """
        msgs = self.message_queue.to_list()
        now = self.ros_time()
        window = self.param("gaze_estimation.window")
        frame_id = self.param("gaze_estimation.frame_id")

        y = None
        stamp = None
        for msg in reversed(msgs):
            if now - seconds_from_ros_time(msg.header.stamp) > window:
                self.log(
                    f"No valid messages within gaze estimation window ({window}) in queue",
                    severity="DEBUG",
                )
                break
            if (
                seconds_from_ros_time(msg.header.stamp)
                <= self.last_gaze_estimation_time + 1e-5
            ):
                self.log(
                    "No new valid messages in queue",
                    severity="DEBUG",
                )
                break
            if (
                msg.left_x != MISSING_DATA
                and msg.left_y != MISSING_DATA
                and msg.right_x != MISSING_DATA
                and msg.right_y != MISSING_DATA
            ):
                x = torch.tensor(
                    [msg.left_x, msg.left_y, msg.right_x, msg.right_y],
                    dtype=torch.float32,
                ).unsqueeze(0)
                with torch.no_grad():
                    y = (
                        self.gaze_estimation_model(x)
                        .detach()
                        .squeeze()
                        .numpy()
                        .tolist()
                    )
                stamp = msg.header.stamp
                self.last_gaze_estimation_time = seconds_from_ros_time(
                    msg.header.stamp
                )
                self.log(f"Gaze estimation: {y}", severity="DEBUG")
                break
        else:
            self.log("No valid messages in queue", severity="DEBUG")

        markers = Markers()
        markers.header.frame_id = frame_id

        if y is not None:
            assert stamp is not None
            markers.header.stamp = stamp
            markers.markers.append(  # type: ignore
                Marker(translation=Point(x=y[0], y=y[1], z=y[2]))
            )
        else:
            markers.header.stamp = self.get_clock().now().to_msg()

        self.last_gaze_estimation_time = seconds_from_ros_time(
            markers.header.stamp
        )

        self.gaze_estimation_publisher.publish(markers)

    ###########################################################################
    # Node lifecycle
    ###########################################################################

    def destroy_node(self) -> None:
        """Clean up resources and destroy the node.

        Stops recording, closes the bag writer, and disconnects
        from the Eyelink tracker before calling parent destroy.
        """

        # Prevent an idle status callback from racing tracker shutdown.
        if hasattr(self, "ttl_idle_timer"):
            self.ttl_idle_timer.cancel()

        try:
            self.stop_retrieval(force=True)
        except Exception as e:
            self.log(
                f"Error stopping recording: {type(e).__name__}: {e}",
                severity="ERROR",
            )

        if self._csv_worker is not None:
            self._csv_worker.close()

        # self.log("Shutting down thread pool")
        # try:
        #     self.tpe.shutdown()
        # except Exception as e:
        #     self.log(f"Error shutting down thread pool: {e}", severity="ERROR")

        if not self.simulate:
            self.log("Closing tracker")
            self.tracker.close()

        if hasattr(self, "smooth_pursuit_server"):
            self.smooth_pursuit_server.destroy()
        super().destroy_node()


def main(args=None):
    """Entry point for the eyelink node."""
    rclpy.init(args=args)

    # Parse non-ROS arguments
    parser = argparse.ArgumentParser()
    parser.add_argument("--debug", action="store_true", default=False)

    non_ros_args = rclpy.utilities.remove_ros_args(args)  # type: ignore
    args, _ = parser.parse_known_args(non_ros_args)

    if args.debug:
        print("Debug mode enabled")
        debugpy.listen(1303)
        print("Waiting for debugger to attach")
        debugpy.wait_for_client()
        print("Debugger attached")

    try:
        executor: (
            ErrorHandlingMultiThreadedExecutor | SingleThreadedExecutor
        ) = ErrorHandlingMultiThreadedExecutor()
        eyelink = Eyelink()
        executor.add_node(eyelink)

        try:
            # eyelink.start_recording(eyelink.param("session_bag_dir"))
            print("Spinning")
            executor.spin()
        finally:
            print("Shutting down eyelink")
            eyelink.destroy_node()
            print("Shutting down executor")
            executor.shutdown()
    except KeyboardInterrupt:
        pass
    finally:
        print("Shutting down rclpy")
        rclpy.try_shutdown()  # type: ignore
