"""Preserve all samples in headerless EyeLink sample-only ASCII exports."""

from types import SimpleNamespace

import pytest

from tabletop_py.gaze.edf import asc_to_df, edf_to_csv


@pytest.mark.parametrize("binocular", [False, True])
@pytest.mark.parametrize("count", [1, 3])
def test_sample_only_ascii_preserves_first_sample(tmp_path, binocular, count):
    path = tmp_path / "samples.asc"
    rows = []
    for index in range(count):
        values = [1000 + index, 10, 20, 30]
        if binocular:
            values.extend([40, 50, 60])
        values.append(95 if index == 0 else 127)
        rows.append("\t".join(map(str, values)))
    path.write_text("\n".join(rows) + "\n")

    result = asc_to_df(str(path))

    assert len(result) == count
    assert result["time"].tolist() == [index / 1000 for index in range(count)]
    assert result["input"].tolist() == [95] + [127] * (count - 1)
    assert result["left_x"].iloc[0] == 10
    if binocular:
        assert result["right_x"].iloc[0] == 40


def test_sync_uses_one_bit_and_preserves_raw_and_unknown(tmp_path):
    path = tmp_path / "samples.asc"
    path.write_text("10 1 1 1 127\n11 1 1 1 94\n12 1 1 1 .\n")
    df = asc_to_df(str(path), {127: 1})
    assert list(df.input_raw[:2]) == [127, 94]
    assert list(df.sync_active[:2]) == [False, True]
    assert df.sync_active.isna().iloc[-1]
    assert df.input.iloc[0] == 1
    with pytest.raises(ValueError, match="one input bit"):
        asc_to_df(str(path), sync_mask=3)


def test_converter_cannot_silently_lose_an_edf_sample(tmp_path, monkeypatch):
    edf = tmp_path / "run.edf"
    edf.write_bytes(b"fake")
    asc = tmp_path / "run.asc"
    asc.write_text("100 1 1 1 95\n")
    monkeypatch.setattr(
        "subprocess.run",
        lambda *_a, **_kw: SimpleNamespace(
            stdout="Converted successfully: 0 events, 2 samples, 1 blocks.\n",
            stderr="",
            returncode=255,
        ),
    )
    with pytest.raises(ValueError, match="reports 2 samples but parsed 1"):
        edf_to_csv(str(edf))
    assert not (tmp_path / "run.csv").exists()
