import json
import math

import numpy as np
from PIL import Image

from n01_sim_harness.kinematics_4ws import FourWSKinematics
from n01_sim_harness.map_world import DynamicObstacle, MapWorld


def make_world(tmp_path, obstacle=None):
    # World convention is bottom-left; the saved PGM is vertically flipped.
    grid = np.full((100, 100), 254, dtype=np.uint8)
    grid[:, 70] = 0
    grid[:5, :] = 205
    pgm = tmp_path / "map.pgm"
    Image.fromarray(np.flipud(grid)).save(pgm)
    (tmp_path / "map.json").write_text(json.dumps({
        "resolution_m": 0.1, "origin": [0.0, 0.0, 0.0],
        "ground_plane": [0.0, 0.0, -0.9]
    }))
    return MapWorld(pgm, obstacles=[] if obstacle is None else [obstacle])


def test_pgm_loading_and_coordinates(tmp_path):
    world = make_world(tmp_path)
    assert world.grid.shape == (100, 100)
    assert world.occupied[50, 70]
    assert world.unknown[2, 20]
    assert world.free[50, 20]
    x, y = world.cell_to_world(20, 50)
    ix, iy = world.world_to_cell(x, y)
    assert (ix, iy) == (20, 50)
    assert world.ground_z(x, y) == -0.9


def test_raycast_static_hit_accuracy(tmp_path):
    world = make_world(tmp_path)
    points = world.raycast(5.0, 5.0, rays=4, max_range=5.0, include_floor=False)
    # First ring begins with the +x ray's wall return at x=7.0.
    assert np.min(np.linalg.norm(points[:, :2] - [7.0, 5.0], axis=1)) <= 0.05
    assert points.dtype == np.float32
    assert np.allclose(np.unique(points[:, 2]), [-0.75, -0.25, 0.30], atol=1e-6)


def test_dynamic_obstacle_occludes_wall(tmp_path):
    pedestrian = DynamicObstacle("pedestrian", 6.0, 5.0)
    world = make_world(tmp_path, pedestrian)
    points = world.raycast(5.0, 5.0, rays=4, max_range=5.0, include_floor=False)
    assert np.min(np.linalg.norm(points[:, :2] - [5.75, 5.0], axis=1)) <= 0.06


def test_4ws_integration_lag_and_eccentricity():
    ideal = FourWSKinematics(steering_tau_s=0.0)
    lagged = FourWSKinematics(steering_tau_s=0.5)
    for _ in range(50):
        ideal.step(0.5, 0.5, 0.02)
        lagged.step(0.5, 0.5, 0.02)
    assert ideal.pose[0] > 0.4
    assert ideal.pose[2] > lagged.pose[2] > 0.0
    eccentric = FourWSKinematics(steering_tau_s=0.0, pivot_eccentricity_x_m=0.055)
    for _ in range(50):
        eccentric.step(0.0, 0.5, 0.02)
    assert np.linalg.norm(eccentric.pose[:2]) > 0.02
    assert math.isclose(eccentric.pose[2], 0.5, abs_tol=0.03)


def test_rectangle_static_dynamic_and_boundary(tmp_path):
    world = make_world(tmp_path, DynamicObstacle("agv", 4.0, 4.0))
    assert world.check_robot_state(6.5, 5.0, 0.0)[0]
    assert world.check_robot_state(4.0, 4.0, 0.0)[1]
    assert world.check_robot_state(2.0, 0.45, 0.0)[2]
    clear = world.check_robot_state(2.0, 7.0, 0.0)
    assert clear[:3] == (False, False, False)
    assert clear[3] > 1.0


def test_timed_pallet_activation(tmp_path):
    pallet = DynamicObstacle("temp_pallet", 3.0, 3.0, appear_s=2.0)
    world = make_world(tmp_path, pallet)
    assert not world.check_robot_state(3.0, 3.0, 0.0, elapsed_s=1.0)[1]
    assert world.check_robot_state(3.0, 3.0, 0.0, elapsed_s=2.1)[1]
