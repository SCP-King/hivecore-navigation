import json
import math
from pathlib import Path

import numpy as np
import pytest
from scipy.ndimage import label

from n01_sim_harness.map_world import DynamicObstacle, MapWorld
from n01_sim_harness.sim_runner import FOOTPRINT, resolve_scenario_map

SCENARIOS = Path(__file__).resolve().parents[1] / "scenarios"
ACCEPTANCE = SCENARIOS / "complex_factory_acceptance_3d.json"


@pytest.fixture(scope="module")
def factory(tmp_path_factory):
    scenario = json.loads(ACCEPTANCE.read_text())
    files = resolve_scenario_map(scenario, ACCEPTANCE, tmp_path_factory.mktemp("factory"))
    return files, MapWorld(files.pgm, files.meta, FOOTPRINT), scenario["cases"][0]


def test_factory_geometry(factory):
    files, world, _ = factory
    scene_path = Path(world.metadata["scene_3d_path"])
    assert scene_path == files.pgm.with_name(files.pgm.stem + "_scene_3d.json")
    assert all(path.is_file() for path in (files.pgm, files.meta, files.pcd, scene_path))
    scene = json.loads(scene_path.read_text())
    assert scene["bounds_xy"] == [0, 0, 60, 40]
    assert world.grid.shape == (800, 1200)
    assert world.resolution == 0.05
    assert world.ground_z(6, 20) == scene["floor_z"]
    assert len(scene["racks"]) == 3
    assert all(rack["tiers"] == 3 and rack["height_m"] == 2.8 for rack in scene["racks"])
    assert scene["lanes"] and scene["zones"]

    with files.pcd.open("rb") as stream:
        while (line := stream.readline()) and line != b"DATA binary\n":
            pass
        assert line == b"DATA binary\n"
        x, y, z = np.frombuffer(stream.read(), dtype="<f4").reshape(-1, 3).T
    ground = scene["floor_z"]
    for centre, bounds, height in (
        ((46, 25.2), (36, 24.6, 56, 25.8), 2.8),
        ((4, 9), (3.75, 8.75, 4.25, 9.25), 4.2),
    ):
        assert world._cell_values(*centre)[0] == 0
        x0, y0, x1, y1 = bounds
        levels = z[(x0 < x) & (x < x1) & (y0 < y) & (y < y1)]
        spacing = max(world.resolution, 0.10)
        assert levels.min() == pytest.approx(ground + spacing)
        assert levels.max() == pytest.approx(ground + height)
        np.testing.assert_allclose(np.diff(np.unique(levels)), spacing, atol=1e-6)
    assert world._cell_values(30, 20)[0] == 254
    assert world._cell_values(46, 32.5)[0] == 254


def test_factory_clearance_and_dead_end(factory):
    _, world, case = factory
    poses = [case["start"], (30, 20), (35, 31), case["goal"], (57.25, 31),
             (44, 13.8), (49, 13.8), (52, 12), (52, 6)]
    safe = world.free & (world.clearance >= 0.85)
    regions, _ = label(safe)
    cells = []
    for pose in poses:
        assert world.verify_pose(pose, 0.85)["safe"], pose
        ix, iy = world.world_to_cell(*pose[:2])
        cells.append((iy, ix))
    assert regions[cells[0]] > 0
    assert all(regions[cell] == regions[cells[0]] for cell in cells)

    x, y = world.cell_to_world(*np.meshgrid(np.arange(world.width), np.arange(world.height)))
    plug = (50.5 <= x) & (x < 53.5) & (11.75 <= y) & (y < 12.0)
    blocked, _ = label(world.free & ~plug)
    assert blocked[cells[-1]] > 0
    assert blocked[cells[-1]] != blocked[cells[0]]

    rows = sorted((rack["bounds_xy"][1], rack["bounds_xy"][3])
                  for rack in json.loads(Path(world.metadata["scene_3d_path"]).read_text())["racks"])
    assert min(next_start - previous_end for (_, previous_end), (next_start, _) in
               zip(rows, rows[1:])) >= 3.2

    actors = [DynamicObstacle.from_dict(item) for item in case["dynamic_obstacles"]]
    assert [sum(item.kind == kind for item in actors)
            for kind in ("r3_agv", "pedestrian", "temp_pallet")] == [2, 3, 2]
    for item in actors:
        assert all(world.verify_pose(point, 0.25)["safe"] for point in item.waypoints)
    # Measure the unobstructed side of each shoulder pallet within its corridor.
    trunk, aisle = actors[-2:]
    assert 24 - (trunk.y + trunk.dimensions[1] / 2) >= 2.2
    assert aisle.y - aisle.dimensions[1] / 2 - rows[1][1] >= 2.2
    transfer_col, _ = world.world_to_cell(48, 13.8)
    assert np.count_nonzero(world.free[:, transfer_col] & (12 <= y[:, transfer_col])
                            & (y[:, transfer_col] < 16)) * world.resolution >= 2.6
    assert (case["id"], case["deadline_s"], case["timeout_s"]) == ("FACTORY-COMPLEX-01", 220, 220)


@pytest.mark.parametrize("loop", [False, True])
def test_waypoint_kinematics(loop):
    actor = DynamicObstacle.from_dict({
        "kind": "r3_agv", "waypoints": [[0, 0], [0, 0], [2, 0], [2, 2]],
        "speed_mps": 2, "loop": loop,
    })
    assert actor.dimensions == (1.16, 0.57)
    assert actor.urdf_model == "r3"
    assert actor.kinematics_at(0.5) == pytest.approx((1, 0, 0, 2, 0, 1))
    assert actor.kinematics_at(1) == pytest.approx((2, 0, math.pi / 2, 0, 2, 2))
    assert actor.kinematics_at(1.5) == pytest.approx((2, 1, math.pi / 2, 0, 2, 3))
    if loop:
        period = (4 + math.sqrt(8)) / 2
        assert actor.kinematics_at(period + 0.5) == pytest.approx(
            (1, 0, 0, 2, 0, 2 * period + 1))
    else:
        assert actor.kinematics_at(10) == pytest.approx((2, 2, math.pi / 2, 0, 0, 4))


def test_triggers_and_snapshot(factory):
    files, _, _ = factory
    actor = DynamicObstacle.from_dict({
        "kind": "pedestrian", "name": "crossing", "waypoints": [[0, 0], [0, 2]],
        "speed_mps": 0.5, "appear_s": 1.0, "trigger_robot_x_min": 10,
        "trigger_robot_x_max": 12, "trigger_robot_y_min": 20, "trigger_robot_y_max": 24,
    })
    legacy = DynamicObstacle("agv", 2, 3, yaw=0.7, vx=3, vy=4, max_travel_s=1)
    world = MapWorld(files.pgm, files.meta, obstacles=[actor, legacy])
    for x, y, t in [(10, 20, 0), (9, 22, 1), (13, 22, 1), (11, 19, 1), (11, 25, 1)]:
        assert not world.update_triggers(x, y, t)
    idle = world.snapshot_obstacles(1)[0]
    assert not idle["active"]
    assert idle["pose"] == (0, 0, math.pi / 2)
    assert idle["vx"] == idle["vy"] == idle["speed_mps"] == idle["distance_travelled_m"] == 0

    assert world.update_triggers(12, 24, 2)
    assert not world.update_triggers(10, 20, 3)
    moving, stopped_legacy = world.snapshot_obstacles(4)
    assert moving == {
        "name": "crossing", "kind": "pedestrian", "pose": (0, 1, math.pi / 2),
        "length_m": 0.5, "width_m": 0.5, "active": True, "urdf_model": "human_3d",
        "vx": 0, "vy": 0.5, "speed_mps": 0.5, "distance_travelled_m": 1,
    }
    finished = world.snapshot_obstacles(12)[0]
    assert finished["active"] and finished["speed_mps"] == 0
    assert finished["distance_travelled_m"] == 2
    assert stopped_legacy["pose"] == (5, 7, 0.7) and not stopped_legacy["active"]
    assert stopped_legacy["distance_travelled_m"] == 5
