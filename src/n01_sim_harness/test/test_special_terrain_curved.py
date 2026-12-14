"""Geometry and sensor acceptance for the narrow S-bend replan scenario."""
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np
import pytest
from scipy.ndimage import distance_transform_edt, label

from n01_sim_harness.curved_geometry import rasterize_curved_corridors, smooth_polyline
from n01_sim_harness.factory_markers import WALL, build_factory_markers
from n01_sim_harness.lidar_model import LidarConfig, simulate_livox_scan
from n01_sim_harness.map_builder import build_map
from n01_sim_harness.map_world import DynamicObstacle, MapWorld
from n01_sim_harness.scene_geometry import orientation
from n01_sim_harness.sim_stack import FOOTPRINT, resolve_scenario_map, scenario_cases

SCENARIO = Path(__file__).resolve().parents[1] / "scenarios/special_terrain_curved_3d.json"


@pytest.fixture(scope="module")
def terrain(tmp_path_factory):
    scenario = json.loads(SCENARIO.read_text())
    files = resolve_scenario_map(scenario, SCENARIO, tmp_path_factory.mktemp("curved_terrain"))
    world = MapWorld(files.pgm, files.meta, FOOTPRINT)
    scene = json.loads(Path(world.metadata["scene_3d_path"]).read_text())
    case, = scenario_cases(scenario)
    actors = [DynamicObstacle.from_dict(entry) for entry in case["dynamic_obstacles"]]
    assert Counter(actor.kind for actor in actors) == {"temp_pallet": 3, "pedestrian": 4, "r3_agv": 1}
    return files, world, scene, case, actors


@pytest.fixture(scope="module")
def blocked_free(terrain):
    _, world, _, _, actors = terrain
    free = world.free.copy()
    x, y = world.cell_to_world(np.arange(world.width), np.arange(world.height))
    for pallet in (actor for actor in actors if actor.kind == "temp_pallet"):
        length, width = pallet.dimensions
        cells = np.ix_(np.abs(y - pallet.y) <= width / 2, np.abs(x - pallet.x) <= length / 2)
        assert world.free[cells].all(), pallet.name
        free[cells] = False
    return free


def _samples(a, b, resolution):
    return np.linspace(a, b, math.ceil(math.dist(a, b) / (resolution / 2)) + 1)


def _assert_connected(world, free, checkpoints):
    clearance = distance_transform_edt(free) * world.resolution
    regions, _ = label(clearance >= 0.70 - 1e-9)
    ix, iy = world.world_to_cell(*np.asarray(checkpoints).T)
    component = regions[iy, ix]
    assert component[0] > 0
    np.testing.assert_array_equal(component, component[0])
    return regions


def test_chaikin_endpoints_and_convex_hull():
    controls = [[0, 0], [2, 2], [4, 0]]
    np.testing.assert_array_equal(smooth_polyline(controls, 0), controls)
    np.testing.assert_array_equal(smooth_polyline(controls, 1),
                                  [[0, 0], [0.5, 0.5], [1.5, 1.5],
                                   [2.5, 1.5], [3.5, 0.5], [4, 0]])
    points = smooth_polyline(controls)
    np.testing.assert_array_equal(points[[0, -1]], [controls[0], controls[-1]])
    x, y = points.T
    assert np.all((0 <= y) & (y <= x) & (y <= 4 - x))


def test_exact_distance_and_overlapping_channel_precedence():
    x = y = np.arange(0.125, 8, 0.25)
    grid = np.full((len(y), len(x)), 205, dtype=np.uint8)
    heights = np.zeros_like(grid, dtype=float)
    xx, yy = np.meshgrid(x, y)
    room = (xx < 1.5) & (1 < yy) & (yy < 3)
    grid[room] = 254
    corridors = [
        {"control_points": [[1, 2], [6, 2]], "width_m": 1, "height_m": 2},
        {"control_points": [[3, 0], [5, 4]], "width_m": 1},
    ]
    walls, lanes = rasterize_curved_corridors(corridors, grid, heights, x, y, 3)

    straight = np.hypot(xx - np.clip(xx, 1, 6), yy - 2)
    along = np.clip((xx - 3 + 2 * yy) / 5, 0, 2)
    diagonal = np.hypot(xx - 3 - along, yy - 2 * along)
    free = room | (straight <= 0.5) | (diagonal <= 0.5)
    expected_height = np.maximum(2 * (straight <= 0.95), 3 * (diagonal <= 0.95))
    expected_height[free] = 0
    np.testing.assert_array_equal(grid == 254, free)
    np.testing.assert_array_equal(grid == 0, expected_height > 0)
    np.testing.assert_array_equal(heights, expected_height)
    assert walls and len(lanes) == 2
    assert all(lane["color"] == "#F3CB35" for lane in lanes)


def test_explicit_solids_take_precedence_and_markers_use_final_grid(tmp_path):
    spec = {
        "bounds_xy": [0, 0, 8, 8], "resolution_m": 0.05, "ground_z_m": -0.92,
        "wall_height_m": 2.8, "rooms": [[1, 1, 7, 5]],
        "curved_corridors": [{"control_points": [[2, 3], [6, 3]], "width_m": 1.0}],
        "walls": [[3.75, 2, 4.25, 4]],
    }
    path = tmp_path / "overlay.json"
    path.write_text(json.dumps(spec))
    files = build_map(path, tmp_path)
    world = MapWorld(files.pgm, files.meta)
    scene = json.loads(Path(world.metadata["scene_3d_path"]).read_text())
    ix, iy = world.world_to_cell([3, 4, 5], 3)
    np.testing.assert_array_equal(world.grid[iy, ix], [254, 0, 254])
    assert len(scene["curved_walls"]) == 2


def test_map_build_voxel_budget_and_oriented_markers(terrain):
    files, world, scene, _, _ = terrain
    scene_path = Path(world.metadata["scene_3d_path"])
    assert all(path.is_file() and path.stat().st_size
               for path in (files.pgm, files.meta, files.pcd, scene_path))
    assert scene["bounds_xy"] == [0, 0, 56, 36]
    assert scene["floor_z"] == -0.92
    assert world.resolution == 0.05 and world.grid.shape == (720, 1120)

    with files.pcd.open("rb") as stream:
        for line in stream:
            if line == b"DATA binary\n":
                break
        assert line == b"DATA binary\n"
        points = np.frombuffer(stream.read(), dtype="<f4").reshape(-1, 3)
    live = points[(-0.86 <= points[:, 2]) & (points[:, 2] <= 0.68)]
    origin = np.array([*live[:, :2].min(axis=0), -0.86], dtype=np.float32)
    voxels = np.floor((live - origin) / 0.10).astype(np.int64)
    assert 0 < len(np.unique(voxels, axis=0)) < 150_000

    walls = scene["curved_walls"]
    markers = [shape for shape in build_factory_markers(scene) if shape.name == "curved_wall"]
    assert 0 < len(walls) == len(markers) < 300
    for wall, marker in zip(walls, markers):
        p0, p1 = np.asarray(wall["p0"]), np.asarray(wall["p1"])
        midpoint = (p0 + p1) / 2
        ix, iy = world.world_to_cell(*midpoint)
        assert world.grid[iy, ix] == 0
        assert marker.kind == "cube" and marker.color == WALL
        assert marker.position == pytest.approx((*midpoint, -0.92 + 2.8 / 2))
        assert marker.scale == pytest.approx((math.dist(p0, p1), 0.45, 2.8))
        dx, dy = p1 - p0
        assert marker.rotation == pytest.approx(orientation(math.atan2(dy, dx)))


def test_direct_route_and_blocked_detour(terrain, blocked_free):
    _, world, scene, case, _ = terrain
    sbend, detour = (lane["points"] for lane in scene["lanes"][-2:])
    sbend_samples = [point for a, b in zip(sbend, sbend[1:])
                     for point in _samples(a, b, world.resolution)]
    detour_samples = [point for a, b in zip(detour, detour[1:])
                      for point in _samples(a, b, world.resolution)]
    common = [case["start"][:2], *sbend_samples, (39.5, 20)]
    _, y = world.cell_to_world(0, np.arange(world.height))
    xi, _ = world.world_to_cell(44.2, 20)
    detour_cut = (4 <= y) & (y <= 9)

    # Remove a cross section on the detour to isolate the direct route.
    direct = world.free.copy()
    direct[detour_cut, xi] = False
    _assert_connected(world, direct, [*common, (44.2, 20), case["goal"][:2]])

    branch = (18.5 <= y) & (y < 21.5)
    assert world.clearance[branch, xi].max() >= 1.45
    assert not blocked_free[branch, xi].any()
    blocked_clearance = distance_transform_edt(blocked_free) * world.resolution
    assert blocked_clearance[branch, xi].max() < 0.45
    regions = _assert_connected(world, blocked_free, [*common, *detour_samples, case["goal"][:2]])

    blocked_without_detour = blocked_free.copy()
    blocked_without_detour[detour_cut, xi] = False
    split, _ = label(blocked_without_detour)
    start, goal = [(iy, ix) for ix, iy in (world.world_to_cell(*case[key][:2])
                                          for key in ("start", "goal"))]
    assert regions[start] == regions[goal] > 0
    assert split[start] > 0 and split[goal] > 0 and split[start] != split[goal]


def test_livox_detects_each_unmapped_pallet(terrain, monkeypatch):
    _, world, _, case, actors = terrain
    assert case["id"] == "TERRAIN-SBEND-REPLAN-01"
    assert case["deadline_s"] == case["timeout_s"] == 280
    assert case["drift_std_m"] == 0.010 and case["expect"] == {"result": "ARRIVED"}
    config = LidarConfig(**case["lidar"])
    assert (config.max_range_m, config.num_rings) == (15.0, 8)
    pallets = [actor for actor in actors if actor.kind == "temp_pallet"]
    pose = (39.5, 20, 0)
    offline = simulate_livox_scan(world, pose, 0, config, np.random.default_rng(42))
    monkeypatch.setattr(world, "obstacles", pallets)
    live = simulate_livox_scan(world, pose, 0, config, np.random.default_rng(42))
    for pallet in pallets:
        near_front = (43.52 <= live[:, 0]) & (live[:, 0] <= 43.68)
        near_center = np.abs(live[:, 1] - pallet.y) < 0.4
        assert (near_front & near_center).any(), pallet.name
        assert not ((43.52 <= offline[:, 0]) & (offline[:, 0] <= 43.68)
                    & (np.abs(offline[:, 1] - pallet.y) < 0.4)).any()


@pytest.mark.parametrize("name", ["human_launch_cross", "human_sbend_exit", "human_detour_exit",
                                  "human_east_bay_cross", "r3_east_patrol"])
def test_actor_sweeps_clear_of_obstacles_and_endpoints(terrain, blocked_free, name):
    _, world, _, case, actors = terrain
    actor, = (actor for actor in actors if actor.name == name)
    assert actor.loop and actor.speed_mps > 0
    if actor.kind == "pedestrian":
        assert actor.yield_distance_m == 1.35 and actor.urdf_model == "human_3d"
        radius = actor.dimensions[1] / 2
    else:
        assert actor.yield_distance_m == 1.55 and actor.urdf_model == "r3"
        # Its circumscribed disk also covers the AGV through every turn.
        radius = math.hypot(*actor.dimensions) / 2
    clearance = distance_transform_edt(blocked_free) * world.resolution
    robot_radius = np.linalg.norm(world.footprint, axis=1).max()
    points = actor.waypoints + actor.waypoints[:1]
    for a, b in zip(points, points[1:]):
        samples = _samples(a, b, world.resolution)
        ix, iy = world.world_to_cell(*samples.T)
        # Account for both cells' half-diagonals and travel between samples.
        assert (clearance[iy, ix] > radius + (math.sqrt(2) + 0.25) * world.resolution).all()
        for pose in (case["start"], case["goal"]):
            assert (np.linalg.norm(samples - pose[:2], axis=1)
                    > radius + robot_radius + world.resolution / 4).all()
