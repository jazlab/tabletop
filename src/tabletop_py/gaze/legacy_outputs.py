"""Keep legacy evaluation and in-sample predictions separate, even with old YAML."""

from pathlib import Path


def prediction_path(directory, filename, *, held_out):
    p = Path(filename)
    return Path(directory) / p.with_name(
        ("held_out_" if held_out else "all_rows_") + p.name
    )
