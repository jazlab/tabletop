import numpy as np
import pytest
from tabletop_tasks.tasks.gaze_raster import (
    raster_geometry,
    raster_lanes,
    raster_samples,
)


def test_interleave_widens_all_but_parity_transitions():
    lanes = raster_lanes()
    assert lanes.shape == (100, 2)
    assert len(np.unique(lanes, axis=0)) == 100
    d = np.linalg.norm(np.diff(lanes, axis=0), axis=1)
    np.testing.assert_allclose(d[[24, 49, 74]], 0.02)
    np.testing.assert_allclose(np.delete(d, [24, 49, 74]), 0.04)


def test_raster_motion_hits_1000_cells_without_grazing_or_intermediate_stops():
    t, p = raster_samples(period_s=0.005)
    assert t[-1] == pytest.approx(318.264, abs=0.02)
    assert np.abs(p).max() <= 0.100001
    midpoint = (p[1:] + p[:-1]) / 2
    index = np.clip(np.floor((midpoint + 0.1) / 0.02).astype(int), 0, 9)
    cells = np.ravel_multi_index(index.T, (10,) * 3)
    dwell = np.bincount(cells, np.diff(t), minlength=1000)
    assert dwell.min() > 0.24
    d = np.linalg.norm(midpoint - (index * 0.02 - 0.09), axis=1)
    closest = np.full(1000, np.inf)
    np.minimum.at(closest, cells, d)
    assert closest.max() < 0.006
    speed = np.linalg.norm(np.diff(p, axis=0), axis=1) / np.diff(t)
    assert speed.max() <= 0.08001
    assert speed[100:-100].min() > 0.02


def test_raster_geometry_has_nonzero_chords_and_tapered_endpoint_curvature():
    pos, curv = raster_geometry()
    assert (np.linalg.norm(np.diff(pos, axis=0), axis=1) > 0).all()
    assert curv[0] == curv[-1] == 0


@pytest.mark.parametrize("period", [0, -0.02, 0.2, np.nan])
def test_reject_aliased_or_invalid_sample_period(period):
    with pytest.raises(ValueError, match="sample period"):
        raster_samples(period)
