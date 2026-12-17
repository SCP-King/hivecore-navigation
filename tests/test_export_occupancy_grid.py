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


def test_mid360_floor_shadow_preserves_room_and_excludes_exterior_returns():
    res = .05
    walls = np.zeros((141, 241), dtype=bool)
    walls[[10, 130], 40:201] = True
    walls[10:131, [40, 200]] = True
    occ = walls.copy()
    occ[70, [10, 25, 215, 230]] = True  # Reflections 0.75 and 1.5 m outside.
    ground = np.zeros_like(occ)
    ground[11:130, 41:200] = True
    ground[:, 106:134] = False  # 1.4 m strip through the origin.

    reachable, kept, boundary, _ = EXPORTER._build_ground_supported_enclosure(
        occ, ground, -6., -3.5, res)

    assert reachable[70, [60, 120, 180]].all()
    assert EXPORTER.label(reachable)[1] == 1
    np.testing.assert_array_equal(kept, walls)
    assert not (reachable | boundary)[occ].any()


def test_masked_origin_prefers_nearest_component_within_search_radius():
    free = np.zeros((25, 30), dtype=bool)
    free[10:13, 7:10] = True
    free[5:20, 15:25] = True
    selected = EXPORTER._select_seed_component(free, -1., -1., .1)
    assert selected[10, 9] and not selected[10, 15]

    fallback = EXPORTER._select_seed_component(free, -1., -1., .1, search_radius_m=.05)
    assert fallback[10, 15] and not fallback[10, 9]
