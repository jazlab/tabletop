"""Check encoder settings reach the production camera node without starting it."""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.utilities import perform_substitutions


@pytest.fixture
def flir_launch(monkeypatch):
    package = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        "flir_encoder_launch_fixture",
        package / "launch/flir_synchronized.launch.py",
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(
        module, "get_package_share_directory", lambda name: str(package)
    )
    monkeypatch.setattr(module, "make_tf_publisher", lambda **_: None)
    monkeypatch.setattr(module, "Node", lambda **kwargs: kwargs)
    return module


def _context(module, monkeypatch, reuse, workers):
    if reuse is None:
        monkeypatch.delenv("TABLETOP_FLIR_REUSE_JPEG", raising=False)
    else:
        monkeypatch.setenv("TABLETOP_FLIR_REUSE_JPEG", reuse)
    monkeypatch.setenv("TABLETOP_FLIR_ARCHIVE_WORKERS", workers)
    context = LaunchContext()
    for arg in module.declare_arguments():
        if arg.name == "camera_param_dir":
            value = str(Path(module.__file__).resolve().parents[1] / "config")
        else:
            value = perform_substitutions(context, arg.default_value)
        context.launch_configurations[arg.name] = value
    return context


@pytest.mark.parametrize(
    "reuse,workers,expected",
    [(None, "0", False), ("1", "0", True), ("0", "8", False)],
)
def test_launch_passes_selected_encoder(
    flir_launch, monkeypatch, reuse, workers, expected
):
    actions = flir_launch.launch_setup(
        _context(flir_launch, monkeypatch, reuse, workers)
    )
    (driver,) = (node for node in actions if isinstance(node, dict))
    (params,) = driver["parameters"]
    assert params["archive_reuse_jpeg"] is expected
    assert params["archive_workers"] == int(workers)
    assert {
        params[f"{cam}.archive_jpeg_quality"] for cam in params["cameras"]
    } == {80}
    assert {
        params[f"{cam}.buffer_queue_size"] for cam in params["cameras"]
    } == {10}


def test_launch_rejects_reusable_codec_with_shared_workers(
    flir_launch, monkeypatch
):
    context = _context(flir_launch, monkeypatch, "1", "8")
    with pytest.raises(ValueError, match="requires archive_workers=0"):
        flir_launch.launch_setup(context)
