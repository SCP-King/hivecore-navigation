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


def test_obstacle_raster_filters_by_component_area_and_total_returns():
    cells = [1, 3, 3, 5, 5, 6, 8, 8, 9, 9, 11, 12, 13, 15, 15, 15, 15]
    x = np.array(cells) + .5
    occupied, removed = EXPORTER._rasterize_obstacles(x, np.ones_like(x), 0., 0., 17, 4, 1.)
    assert removed == 4
    assert np.flatnonzero(occupied[1]).tolist() == [8, 9, 11, 12, 13, 15]


def test_point_support_excludes_self_and_uses_vertical_distance():
    z = np.array([0., .01, .02, .03, .20, 1., 1., 1., 1.])
    xy = np.zeros_like(z)
    keep = EXPORTER._supported_obstacle_points(xy, xy, z)
    assert keep.tolist() == [True] * 5 + [False] * 4
