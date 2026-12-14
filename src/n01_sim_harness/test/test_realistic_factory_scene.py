"""Geometry and sensor acceptance checks for the 70 m factory."""
from base64 import b64decode
from collections import Counter
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np
import pytest
from scipy.ndimage import distance_transform_edt, label, minimum_filter

from n01_sim_harness.actor_markers import build_humanoid_markers
from n01_sim_harness.kinematics_4ws import FourWSKinematics
from n01_sim_harness.lidar_model import LidarConfig, sensor_origin, simulate_livox_scan
from n01_sim_harness.map_world import DynamicObstacle, MapWorld
from n01_sim_harness.sim_stack import FOOTPRINT, resolve_scenario_map, scenario_cases, world_command

SCENARIO = Path(__file__).resolve().parents[1] / "scenarios/complex_factory_realistic_3d.json"


@pytest.fixture(scope="module")
def factory(tmp_path_factory):
    scenario = json.loads(SCENARIO.read_text())
    files = resolve_scenario_map(scenario, SCENARIO, tmp_path_factory.mktemp("realistic_factory"))
    world = MapWorld(files.pgm, files.meta, FOOTPRINT)
    scene = json.loads(Path(world.metadata["scene_3d_path"]).read_text())
    case, = scenario_cases(scenario)
    return files, world, scene, case


def test_factory_build_and_density(factory):
    files, world, scene, _ = factory
    scene_path = Path(world.metadata["scene_3d_path"])
    assert scene_path == files.pgm.with_name(files.pgm.stem + "_scene_3d.json")
    assert all(path.is_file() and path.stat().st_size
               for path in (files.pgm, files.meta, files.pcd, scene_path))
    assert scene["bounds_xy"] == [0, 0, 70, 48]
    assert world.resolution == 0.05
    assert world.grid.shape == (960, 1400)
    assert len(scene["walls"]) >= 12 and len(scene["boxes"]) >= 20
    assert len(scene["pillars"]) >= 6 and len(scene["zones"]) >= 5
    assert len(scene["lanes"]) >= 10

    racks = sorted(scene["racks"], key=lambda rack: rack["bounds_xy"][1])
    assert len(racks) == 4
    for rack in racks:
        assert (rack["height_m"], rack["tiers"]) == (2.8, 3)
        assert rack["bounds_xy"][2] == 66
    gaps = [(a["bounds_xy"][3], b["bounds_xy"][1]) for a, b in zip(racks, racks[1:])]
    assert all(north - south >= 3.4 for south, north in gaps)
    assert sum(gaps[1]) / 2 == pytest.approx(34.5)

    with files.pcd.open("rb") as stream:
        header = {}
        for line in stream:
            if line == b"DATA binary\n":
                break
            key, _, value = line.strip().partition(b" ")
            header[key] = value
        assert line == b"DATA binary\n"
        assert int(header[b"POINTS"]) > np.count_nonzero(world.free)
        assert files.pcd.stat().st_size - stream.tell() == int(header[b"POINTS"]) * 12


def test_factory_pcd_fits_live_voxel_budget_and_covers_obstacle_boundaries(factory):
    files, world, scene, _ = factory
    with files.pcd.open("rb") as stream:
        for line in stream:
            if line == b"DATA binary\n":
                break
        assert line == b"DATA binary\n"
        points = np.frombuffer(stream.read(), dtype="<f4").reshape(-1, 3)

    min_z, max_z = -0.86, 0.68
    live = points[(min_z <= points[:, 2]) & (points[:, 2] <= max_z)]
    # Match static_map_node's XY origin and configured Z origin.
    origin = np.array([*live[:, :2].min(axis=0), min_z], dtype=np.float32)
    voxels = np.floor((live - origin) / 0.10).astype(np.int64)
    assert len(np.unique(voxels, axis=0)) < 500_000

    x, y = world.cell_to_world(np.arange(world.width), np.arange(world.height))
    half_cell = world.resolution / 2 - 1e-9
    heights = np.zeros(world.grid.shape)
    for group in ("walls", "racks", "boxes", "pillars"):
        for obstacle in scene[group]:
            x0, y0, x1, y1 = obstacle["bounds_xy"]
            footprint = np.ix_((y + half_cell > y0) & (y - half_cell < y1),
                               (x + half_cell > x0) & (x - half_cell < x1))
            heights[footprint] = np.maximum(heights[footprint], obstacle["height_m"])
    np.testing.assert_array_equal(world.occupied, heights > 0)

    boundary = heights > minimum_filter(heights, size=3, mode="constant", cval=0)
    ix, iy = world.world_to_cell(*live[:, :2].T)
    covered = np.zeros_like(boundary)
    covered[iy, ix] = True
    np.testing.assert_array_equal(covered, boundary)

    iy, ix = np.nonzero(world.free)
    floor = points[points[:, 2] == np.float32(scene["floor_z"])]
    expected_floor = np.column_stack((x[ix], y[iy], np.full(len(ix), scene["floor_z"])))
    np.testing.assert_array_equal(floor, expected_floor.astype(np.float32))


def test_connected_route_and_single_bay_entrance(factory):
    _, world, _, case = factory
    poses = [case["start"], (17.9, 22), (30, 22), (30, 33), (30, 11),
             (42, 22), (42, 34.5), case["goal"], (67.5, 34.5), (67.5, 14),
             (48, 14), (57.9, 12.4), (57.9, 6)]
    regions, _ = label(world.free & (world.clearance >= 0.85))
    cells = []
    for pose in poses:
        assert world.verify_pose(pose, 0.85)["safe"], pose
        ix, iy = world.world_to_cell(*pose[:2])
        cells.append((iy, ix))
    assert regions[cells[0]] > 0
    assert all(regions[cell] == regions[cells[0]] for cell in cells)

    free = world.free.copy()
    left, bottom = world.world_to_cell(56.201, 12.251)
    right, top = world.world_to_cell(59.601, 12.501)
    free[bottom:top, left:right] = False
    regions, _ = label(free)
    assert regions[cells[-1]] > 0
    assert regions[cells[-1]] != regions[cells[0]]

    columns = np.arange(world.width)
    rows = np.arange(world.height)
    x, y = world.cell_to_world(columns, rows)
    assert world.free[np.ix_((19.9 <= y) & (y < 24.1), (17.75 <= x) & (x < 18.0))].all()
    assert world.free[np.ix_((12.5 <= y) & (y < 15.7), (43 <= x) & (x < 51.5))].all()


def test_actor_sweeps_and_pallet_bypasses(factory):
    files, world, _, case = factory
    actors = [DynamicObstacle.from_dict(item) for item in case["dynamic_obstacles"]]
    assert Counter(actor.kind for actor in actors) == {"r3_agv": 3, "pedestrian": 13, "temp_pallet": 4}
    assert len({actor.name for actor in actors}) == 20
    world_with_pallets = MapWorld(files.pgm, files.meta, FOOTPRINT)
    pallets = [actor for actor in actors if actor.kind == "temp_pallet"]
    for pallet in pallets:
        length, width = pallet.dimensions
        ix, iy = world.world_to_cell(
            np.array([pallet.x - length / 2, pallet.x + length / 2]),
            np.array([pallet.y - width / 2, pallet.y + width / 2]))
        footprint = np.s_[iy[0]:iy[1] + 1, ix[0]:ix[1] + 1]
        assert world_with_pallets.free[footprint].all(), pallet.name
        world_with_pallets.free[footprint] = False
    world_with_pallets.clearance = distance_transform_edt(world_with_pallets.free) * world.resolution

    # A contiguous 2.2 m band on the passing side must remain free across the whole pallet.
    bypasses = {
        "receiving_shoulder_pallet": (21.5, 23.7),
        "spine_shoulder_pallet": (19.1, 21.3),
        "high_bay_shoulder_pallet": (33.2, 35.4),
        "workshop_shoulder_pallet": (13.4, 15.6),
    }
    x, y = world.cell_to_world(np.arange(world.width), np.arange(world.height))
    for pallet in pallets:
        south, north = bypasses[pallet.name]
        across = np.abs(x - pallet.x) <= pallet.dimensions[0] / 2
        along = (south <= y) & (y < north)
        assert np.count_nonzero(along) * world.resolution >= 2.2
        assert world_with_pallets.free[np.ix_(along, across)].all(), pallet.name

    robot_radius = np.linalg.norm(world.footprint, axis=1).max()
    robot_min, robot_max = world.footprint.min(axis=0), world.footprint.max(axis=0)
    # Allow for motion between samples and both cells' center-to-corner distance.
    untested_travel = world.resolution / 4
    grid_margin = math.sqrt(2) * world.resolution
    for actor in actors:
        points = actor.waypoints or ((actor.x, actor.y),)
        if not actor.circular:
            separation = math.hypot(*actor.dimensions) / 2 + robot_radius
            for pose in (case["start"], case["goal"]):
                assert all(math.dist(point, pose[:2]) > separation for point in points), actor.name
        if actor in pallets:
            continue
        assert actor.urdf_model == {"r3_agv": "r3", "pedestrian": "human_3d"}[actor.kind]
        assert len(set(points)) >= 2, actor.name
        if actor.loop:
            points += points[:1]
        for a, b in zip(points, points[1:]):
            if a == b:
                continue
            distance = math.dist(a, b)
            samples = np.linspace(a, b, math.ceil(distance / (world.resolution / 2)) + 1)
            ix, iy = world.world_to_cell(*samples.T)
            if actor.circular:
                radius = actor.dimensions[1] / 2 + untested_travel
                assert np.all(world_with_pallets.clearance[iy, ix] > radius + grid_margin), actor.name

                portal = np.clip(samples, (17.75, 19.9), (18.0, 24.1))
                assert np.all(np.linalg.norm(samples - portal, axis=1) > radius), actor.name
                for x, y, yaw in (case["start"], case["goal"]):
                    c, s = math.cos(yaw), math.sin(yaw)
                    local = (samples - (x, y)) @ np.array([[c, -s], [s, c]])
                    closest = np.clip(local, robot_min, robot_max)
                    assert np.all(np.linalg.norm(local - closest, axis=1) > radius), actor.name
                continue
            # Check the oriented AGV along the full segment, including the turnaround.
            heading = (np.asarray(b) - a) / distance
            lateral = np.array([-heading[1], heading[0]])
            length, width = actor.dimensions
            corners = (np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
                       @ np.array([heading * length / 2, lateral * width / 2]))
            offsets = world._footprint_samples(corners)
            px, py = world.world_to_cell(*(samples[:, None, :] + offsets).transpose(2, 0, 1))
            assert world_with_pallets.free[py, px].all(), actor.name


def test_factory_actor_yield_distances(factory):
    _, _, _, case = factory
    assert case["id"] == "FACTORY-REALISTIC-01"
    for kind, count, distance in (("pedestrian", 13, 1.35), ("r3_agv", 3, 1.55)):
        actors = [item for item in case["dynamic_obstacles"] if item["kind"] == kind]
        assert len(actors) == count
        assert all(item["yield_distance_m"] == distance for item in actors)


@pytest.mark.parametrize("clear_y", [19.5, 21.5], ids=["behind", "beyond_range"])
def test_pedestrian_yields_ahead_and_resumes_when_clear(factory, monkeypatch, clear_y):
    _, world, _, _ = factory
    human = DynamicObstacle(
        "pedestrian", 12.0, 19.5, waypoints=((12.0, 19.5), (12.0, 28.0)),
        speed_mps=0.5, yield_distance_m=1.35,
    )
    monkeypatch.setattr(world, "obstacles", [human])
    dt = 0.25
    elapsed = 1.0
    world.update_triggers(12.0, clear_y, elapsed, dt=dt)
    walking, = world.snapshot_obstacles(elapsed)
    assert walking["speed_mps"] == human.speed_mps

    def markers(actor):
        return build_humanoid_markers(
            actor["pose"], 0.0, actor["distance_travelled_m"], actor["speed_mps"],
            yielding=actor.get("yielding", False),
        )

    walking_markers = markers(walking)

    # The legacy call still updates triggers without advancing the yield state.
    world.update_triggers(12.0, 21.25, elapsed)
    assert not human.yielding
    assert human.paused_s == 0.0

    for robot_y in (21.25, 21.25, 20.5):
        elapsed += dt
        world.update_triggers(12.0, robot_y, elapsed, dt=dt)
        paused, = world.snapshot_obstacles(elapsed)
        assert human.yielding
        assert paused["speed_mps"] == 0.0
        assert paused["pose"] == walking["pose"]
        assert paused["distance_travelled_m"] == walking["distance_travelled_m"]
        assert markers(paused) == walking_markers

    assert world.check_robot_state(12.0, 20.5, math.pi / 2, elapsed).collision_dynamic

    elapsed += dt
    world.update_triggers(12.0, clear_y, elapsed, dt=dt)
    resumed, = world.snapshot_obstacles(elapsed)
    assert not human.yielding
    assert resumed["speed_mps"] == human.speed_mps
    x, y, yaw = paused["pose"]
    step_distance = human.speed_mps * dt
    assert resumed["pose"] == (x, y + step_distance, yaw)
    assert resumed["distance_travelled_m"] == paused["distance_travelled_m"] + step_distance


def test_crowds_walk_simultaneously_through_each_zone(factory, monkeypatch):
    _, world, _, case = factory
    actors = [DynamicObstacle.from_dict(item) for item in case["dynamic_obstacles"]]
    monkeypatch.setattr(world, "obstacles", actors)
    checkpoints = {
        8.0: ((0, 15, 17.75, 29), {
            "human_dock_patrol", "human_dock_cross_south", "human_dock_oncoming",
        }),
        19.5: ((18.15, 15, 30, 26), {
            "human_blind_corner", "human_spine_pair_north", "human_spine_cross_mid",
            "r3_spine_oncoming",
        }),
        32.0: ((28, 18, 44, 39), {
            "human_crossroad_walk", "human_crossroad_counter", "human_east_turn_walk",
            "r3_crossroad_crossing",
        }),
        49.0: ((43, 26, 67.5, 43), {
            "human_aisle_oncoming", "human_aisle_second_worker", "human_highbay_south_aisle",
            "r3_warehouse_patrol",
        }),
    }
    # Advance the trigger coordinates by 0.5 m per second to exercise staggered starts.
    for elapsed, robot_x in enumerate(np.arange(case["start"][0], max(checkpoints) + 0.5, 0.5)):
        world.update_triggers(robot_x, case["start"][1], elapsed)
        if robot_x not in checkpoints:
            continue
        (x0, y0, x1, y1), expected = checkpoints[robot_x]
        moving = set()
        for actor in world.snapshot_obstacles(elapsed):
            x, y, _ = actor["pose"]
            if actor["active"] and actor["speed_mps"] > 0 and x0 <= x <= x1 and y0 <= y <= y1:
                moving.add(actor["name"])
        assert expected <= moving


def test_lidar_waiting_pedestrian_is_occluded_by_staging_screen(factory, monkeypatch):
    _, world, scene, case = factory
    config = LidarConfig(**case["lidar"])
    human = DynamicObstacle.from_dict(next(
        item for item in case["dynamic_obstacles"] if item["name"] == "human_blind_corner"))
    pose = (14.0, 22.0, 0.0)
    waiting = human.pose_at(0)[:2]
    assert human.present(0) and not human.active(0)
    assert waiting == (20.5, 15.8)

    def returns_near(center, time):
        scan = simulate_livox_scan(world, pose, time, config)
        return np.count_nonzero(np.linalg.norm(scan[:, :2] - center, axis=1) < 0.45)

    with monkeypatch.context() as patch:
        patch.setattr(world, "obstacles", [human])
        assert returns_near(waiting, 0) == 0

        # Remove only the staging screen as a control for range and actor visibility.
        screen, = [wall for wall in scene["walls"] if wall.get("name") == "Blind pedestrian staging screen"]
        x0, y0, x1, y1 = screen["bounds_xy"]
        left, bottom = world.world_to_cell(x0 + 0.01, y0 + 0.01)
        right, top = world.world_to_cell(x1 - 0.01, y1 - 0.01)
        occupied = world.occupied.copy()
        occupied[bottom:top + 1, left:right + 1] = False
        with patch.context() as without_screen:
            without_screen.setattr(world, "occupied", occupied)
            assert returns_near(waiting, 0) > 0

        assert not world.update_triggers(14, 22, 1)
        assert world.update_triggers(15, 22, 2)
        elapsed = 2 + (21.5 - waiting[1]) / human.speed_mps
        emerged = (20.5, 21.5)
        assert human.pose_at(elapsed)[:2] == pytest.approx(emerged)
        assert returns_near(emerged, elapsed) > 0
        patch.setattr(world, "obstacles", [])
        assert returns_near(emerged, elapsed) == 0


def test_lidar_15m_range_clips_factory_walls_and_actors(factory, monkeypatch):
    _, world, _, case = factory
    config = LidarConfig(**case["lidar"])
    assert config.max_range_m == 15.0
    # Use a near-horizontal side-looking ring to see the low AGV in the long scan.
    pose = (*case["start"][:2], math.pi / 2)
    origin = sensor_origin(pose, world.ground_z(*pose[:2]), config)
    extended = replace(config, max_range_m=28)
    walls = simulate_livox_scan(world, pose, 0, extended)
    assert np.any(np.linalg.norm(walls - origin, axis=1) > 15.0)

    actor = DynamicObstacle.from_dict(next(
        item for item in case["dynamic_obstacles"] if item["name"] == "r3_spine_oncoming"))
    monkeypatch.setattr(world, "obstacles", [actor])
    assert world.update_triggers(18.5, 22.0, 1.0)
    center = actor.pose_at(1.0)[:2]
    assert center == pytest.approx((30.0, 23.2))
    long_scan = simulate_livox_scan(world, pose, 1, extended)
    assert np.any(np.linalg.norm(long_scan[:, :2] - center, axis=1) < 0.75)
    short_scan = simulate_livox_scan(world, pose, 1, config)
    assert len(short_scan) > 0
    assert np.all(np.linalg.norm(short_scan - origin, axis=1) <= 15.0 + 1e-5)
    assert not np.any(np.linalg.norm(short_scan[:, :2] - center, axis=1) < 0.75)


def test_lidar_crossroad_corner_shields_north_approach(factory, monkeypatch):
    _, world, _, case = factory
    config = LidarConfig(**case["lidar"])
    agv = DynamicObstacle.from_dict(next(
        item for item in case["dynamic_obstacles"] if item["name"] == "r3_crossroad_crossing"))
    monkeypatch.setattr(world, "obstacles", [agv])
    assert world.update_triggers(20.0, 22.0, 0.0)
    pose = (23.0, 22.0, 0.0)
    for y, visible in ((30.0, False), (23.0, True)):
        elapsed = (agv.y - y) / agv.speed_mps
        scan = simulate_livox_scan(world, pose, elapsed, config)
        hits = np.linalg.norm(scan[:, :2] - agv.pose_at(elapsed)[:2], axis=1) < 0.7
        assert bool(hits.any()) is visible


def test_runner_forwards_case_and_scenario_localization_noise(factory):
    files, _, _, case = factory
    assert (case["id"], case["deadline_s"], case["timeout_s"]) == ("FACTORY-REALISTIC-01", 300, 300)
    assert case["expect"] == {"result": "ARRIVED"}
    inherited, overridden = scenario_cases({
        "drift_std_m": 0.02, "localization_jitter_tau_s": 30.0,
        "cases": [{}, case | {"localization_jitter_tau_s": 25.0}],
    })
    assert inherited["drift_std_m"] == 0.02
    assert inherited["localization_jitter_tau_s"] == 30.0
    encoded = next(arg.split(":=", 1)[1] for arg in world_command(overridden, files)
                   if arg.startswith("case_json_b64:="))
    payload = json.loads(b64decode(encoded))
    assert payload["drift_std_m"] == 0.010
    assert payload["localization_jitter_tau_s"] == 25.0


def test_localization_jitter_has_one_centimetre_std_without_moving_robot(monkeypatch):
    start = (6.0, 22.0, 0.0)
    plant = FourWSKinematics(*start, localization_jitter_std_m=0.010)
    monkeypatch.setattr(plant, "inverse", plant.fallback_inverse)
    poses = np.empty((60_000, 3))
    offsets = np.zeros((len(poses) + 1, 2))
    for i in range(len(poses)):
        pose, _ = plant.step(0.0, 0.0)
        poses[i] = pose
        offsets[i + 1] = plant.localization_pose()[:2] - pose[:2]
    np.testing.assert_array_equal(poses, np.broadcast_to(start, poses.shape))

    cumulative_path = np.r_[0.0, np.linalg.norm(np.diff(offsets, axis=0), axis=1).cumsum()]
    window = 250  # 5 s at 50 Hz
    assert np.max(cumulative_path[window:] - cumulative_path[:-window]) < 0.25
    windows = np.lib.stride_tricks.sliding_window_view(offsets, window + 1, axis=0)
    excursion_bound = np.linalg.norm(np.ptp(windows, axis=-1), axis=1)
    assert excursion_bound.max() < 0.08

    steady_state = offsets[5_000:]  # Discard the first five time constants.
    np.testing.assert_allclose(steady_state.std(axis=0), 0.010, atol=0.0015)
