from array import array
from importlib import import_module
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage


def test_preview_reuses_archive_stream_and_bounds_color_decode(monkeypatch):
    # The supervisor runs the preview as a standalone script. Do the same
    # here: no MoveIt/commander imports or hardware dependences are necessary.
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[1] / "tabletop_rig/nodes")
    )
    camera_preview = import_module("camera_preview")
    node = camera_preview.Node
    monkeypatch.setattr(node, "__init__", lambda self, *args, **kwargs: None)
    params = {"camera_name": "left_bottom_cam", "publish_color": True}
    monkeypatch.setattr(
        node,
        "declare_parameter",
        lambda self, key, default: SimpleNamespace(
            value=params.get(key, default)
        ),
    )
    mono, color = Mock(), Mock()
    monkeypatch.setattr(
        node, "create_publisher", Mock(side_effect=[mono, color])
    )
    subscribe = Mock()
    monkeypatch.setattr(node, "create_subscription", subscribe)
    monkeypatch.setattr(node, "get_logger", lambda self: Mock())
    preview = camera_preview.CameraPreview()
    assert subscribe.call_args.args[:2] == (
        CompressedImage,
        "/cam_sync/left_bottom_cam/archive_preview",
    )
    clock = iter([10, 20, 200_000_010])
    monkeypatch.setattr(camera_preview, "monotonic_ns", lambda: next(clock))
    ok, data = cv2.imencode(
        ".jpg", np.full((16, 24, 3), (10, 20, 230), np.uint8)
    )
    assert ok
    frame = CompressedImage(data=array("B", data.tobytes()))
    preview._receive(frame)
    preview._receive(frame)  # 10 ns later: no second decode or publish
    preview._receive(
        CompressedImage()
    )  # empty codec input is a warning, not a dead node
    mono.publish.assert_called_once()
    color.publish.assert_called_once()
    assert mono.publish.call_args.args[0].encoding == "mono8"
    assert color.publish.call_args.args[0].encoding == "bgr8"
    assert color.publish.call_args.args[0].data[2] > 200
