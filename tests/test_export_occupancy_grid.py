import importlib.util
from pathlib import Path

import numpy as np


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "export_occupancy_grid.py"
SPEC = importlib.util.spec_from_file_location("export_occupancy_grid", SCRIPT)
EXPORTER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(EXPORTER)


def test_smooth_local_ground_tracks_bow_without_absorbing_low_obstacle():
    gx, gy = np.meshgrid(np.arange(0., 20., .25), np.arange(0., 4., .25))
    x, y = gx.ravel(), gy.ravel()
    bow = .08 * ((x - 10.) / 10.) ** 2
    # Add a supported 8 cm obstacle on top of floor returns in the same area.
    obstacle = (x >= 8.) & (x <= 12.) & (y >= 1.) & (y <= 3.)
    xs = np.concatenate((x, x[obstacle]))
    ys = np.concatenate((y, y[obstacle]))
    residual = np.concatenate((bow, bow[obstacle] + .08))
    correction, metadata = EXPORTER._smooth_local_ground(xs, ys, residual)
    local = residual - correction
    assert metadata["method"] == "robust_equal_area_gaussian_residual_field"
    assert abs(np.median(local[:len(x)])) < .01
    assert np.percentile(np.abs(local[:len(x)]), 95) < .025
    assert np.percentile(local[len(x):], 25) > .06


def test_obstacle_raster_removes_only_unsupported_single_cells():
    x = np.array([.12, .32, .33, .52, .52])
    y = np.array([.12, .12, .12, .12, .12])
    occupied, removed = EXPORTER._rasterize_obstacles(x, y, 0., 0., 10, 4, .1)
    assert removed == 1
    assert not occupied[1, 1]
    assert occupied[1, 3]  # two returns in one cell
    assert occupied[1, 5]
