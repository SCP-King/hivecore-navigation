"""Unit tests for mapping/localization blind-spot coverage analysis and 2D/3D overlays."""
import sys
from pathlib import Path

import numpy as np
from PIL import Image

APP_DIR = Path(__file__).resolve().parents[1]
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from coverage_analysis import detect_localization_missed, detect_mapping_blind_holes
from gui_3d_view import build_3d_figure
from gui_map_render import draw_grid_overlay


def test_mapping_blind_holes_flags_unscanned_gap_inside_range():
    # 10m x 10m grid at 0.2m resolution: floor covers most of room except a 2m x 2m blind hole.
    data = np.full((50, 50), -1, dtype=np.int8)
    data[5:45, 5:45] = 0
    data[20:30, 30:40] = -1  # unscanned blind pocket around x in [1.0, 3.0], y in [-1.0, 1.0]
    floor_grid = (data, -5.0, -5.0, 0.2)
    obs_grid = (np.full((50, 50), -1, dtype=np.int8), -5.0, -5.0, 0.2)

    holes = detect_mapping_blind_holes(obs_grid, floor_grid, pose=(0.0, 0.0, 0.0), range_m=10.0)
    assert len(holes) > 0
    # Hole center near (2.0, 0.0) must be detected.
    assert np.any((holes[:, 0] > 1.0) & (holes[:, 0] < 3.0) & (np.abs(holes[:, 1]) < 1.0))
    # Points inside self blind radius (< 0.55m) must not be flagged.
    assert np.all(np.hypot(holes[:, 0], holes[:, 1]) >= 0.50)


def test_localization_missed_separates_missed_prior_and_unmapped_live():
    ref = np.full((60, 60), -1, dtype=np.int8)
    live = np.full((60, 60), -1, dtype=np.int8)
    # Shared wall at y = +3.0m (row 45)
    ref[45, 15:45] = 100
    live[45, 15:45] = 100
    # Prior-only wall at y = -3.0m (row 15) -> missed / occluded in live scan
    ref[15, 20:40] = 100
    # Live-only new obstacle at x = +4.0m, y = 0.0m -> unmapped obstacle
    live[28:32, 49:52] = 100

    missed_prior, unmapped_live = detect_localization_missed(
        (ref, -6.0, -6.0, 0.2),
        (live, -6.0, -6.0, 0.2),
        pose=(0.0, 0.0, 0.0),
        range_m=10.0,
        tol_cells=2,
    )
    assert len(missed_prior) > 0
    assert np.all(missed_prior[:, 1] < -1.5)
    assert len(unmapped_live) > 0
    assert np.all(unmapped_live[:, 0] > 2.5)


def test_3d_and_2d_overlays_include_lidar_rings_and_missed_markers():
    missed = np.array([[2.0, 1.0], [2.5, -1.0]], dtype=np.float32)
    fig = build_3d_figure(pose=(0.0, 0.0, 0.0), ground_z=-0.92, missed_xy=missed)
    names = {trace["name"] for trace in fig["data"]}
    assert "雷达有效范围(15m)" in names
    assert "近场盲区(0.5m)" in names
    assert "漏检/盲区" in names

    img = Image.new("RGB", (600, 600), (11, 17, 32))
    out = draw_grid_overlay(
        img,
        {"x0": -20.0, "y0": -20.0, "size_m": 40.0},
        pose=(0.0, 0.0, 0.0),
        trail=[],
        goal_xy=None,
        missed_xy=missed,
    )
    arr = np.asarray(out)
    # Amber missed-area pixel (249, 115, 22) and magenta 15m ring (224, 64, 251) must be drawn.
    assert np.any((arr[:, :, 0] == 249) & (arr[:, :, 1] == 115) & (arr[:, :, 2] == 22))
    assert np.any((arr[:, :, 0] == 224) & (arr[:, :, 1] == 64) & (arr[:, :, 2] == 251))
