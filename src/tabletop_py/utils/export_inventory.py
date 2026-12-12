"""Reconcile the recorded MCAP inventory with the offline export manifest."""

from pathlib import Path

import yaml

IMAGE_TYPES = {
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
    "flir_camera_msgs/msg/ArchiveFrame",
}


def read_metadata(bag: Path, skip_unmatched: bool):
    metadata_path = bag / "metadata.yaml"
    info = yaml.safe_load(metadata_path.read_text())[
        "rosbag2_bagfile_information"
    ]
    if info["storage_identifier"] != "mcap":
        raise RuntimeError("This launcher requires a finalized MCAP bag.")
    files = info.get("relative_file_paths", [])
    if not files:
        raise RuntimeError("Bag metadata contains no storage files.")
    seen = set()
    for name in files:
        file = (bag / name).resolve(strict=True)
        if not file.is_relative_to(bag) or not file.is_file():
            raise RuntimeError(
                "Storage files must remain inside the source bag."
            )
        stat = file.stat()
        identity = stat.st_dev, stat.st_ino
        if identity in seen:
            raise RuntimeError(f"Duplicate source split path or inode: {name}")
        seen.add(identity)
    selected, excluded = {}, {}
    active_images = 0
    for item in info["topics_with_message_count"]:
        name = item["topic_metadata"]["name"]
        kind = item["topic_metadata"]["type"]
        count = item["message_count"]
        if name in selected or name in excluded:
            raise RuntimeError(f"Duplicate topic in bag metadata: {name}")
        unmatched = "/image_raw_unmatched" in name and kind in IMAGE_TYPES
        if unmatched and count and not skip_unmatched:
            raise RuntimeError(
                "Unmatched images are present. To intentionally omit only these "
                "images, use --skip-unmatched-images. Metadata and originals remain."
            )
        target = excluded if unmatched and skip_unmatched else selected
        target[name] = count
        if target is selected and kind in IMAGE_TYPES and count:
            active_images += 1
    if (
        sum(selected.values()) + sum(excluded.values())
        != info["message_count"]
    ):
        raise RuntimeError("Source metadata topic counts do not reconcile.")
    return selected, excluded, active_images


def validate_manifest(manifest: dict, selected: dict) -> None:
    if not manifest.get("complete") or manifest.get("total_failed", 1):
        raise RuntimeError(
            "Export is incomplete or reports conversion failures."
        )
    total = sum(selected.values())
    if (
        manifest.get("total_expected") != total
        or manifest.get("total_succeeded") != total
    ):
        raise RuntimeError(
            "Export total differs from the selected source count."
        )
    topics = manifest["topics"]
    if len({item["topic"] for item in topics}) != len(topics):
        raise RuntimeError("Duplicate topic in export manifest.")
    actual = {item["topic"]: item["succeeded"] for item in topics}
    if (
        set(actual) - set(selected)
        or any(
            actual.get(name, 0) != count for name, count in selected.items()
        )
        or any(item.get("failed", 0) for item in topics)
    ):
        raise RuntimeError(
            "Per-topic export counts differ from source metadata."
        )
