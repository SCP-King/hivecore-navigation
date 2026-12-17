import hashlib
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

from n01_static_map.static_map_node import parse_pcd_xyz
import numpy as np
from PIL import Image
import pytest

from n01_sim_harness import endurance_runner as endurance
from n01_sim_harness.map_builder import build_map, ground_coefficients
from n01_sim_harness.map_world import DynamicObstacle, MapWorld
from n01_sim_harness.sim_runner import (
    DEFAULT_MAP, FOOTPRINT, ProcessSet, _observe_goal, controller_command,
    resolve_scenario_map, stack_command, world_command,
)

SCENARIOS = Path(__file__).resolve().parents[1] / "scenarios"


def test_factory_map_round_trip(tmp_path):
    scenario = SCENARIOS / "stage3_custom_map_smoke.json"
    config = json.loads(scenario.read_text())
    files = resolve_scenario_map(config, scenario, tmp_path)
    meta = json.loads(files.meta.read_text())
    profile = json.loads(files.pcd.with_suffix(".pcd.n01.json").read_text())
    world = MapWorld(files.pgm, files.meta, FOOTPRINT)
    assert files.pgm.parent == tmp_path / "custom_map"
    assert (world.width, world.height) == tuple(meta["size_px"]) == (480, 320)
    assert (meta["width"], meta["height"]) == (480, 320)
    assert meta["ground_plane"] == [0, 0, 1, 0.92]
    assert world.ground_z(1.0, 5.0) == pytest.approx(-0.92)
    assert ground_coefficients({"ground_plane": [2, 4, 2, -6]}) == (-1, -2, 3)
    with pytest.raises(ValueError, match="ground_plane"):
        ground_coefficients({"ground_plane": [0, 0, 0, 0]})
    assert (meta["occupied_thresh"], meta["free_thresh"]) == (0.65, 0.196)
    with Image.open(files.pgm) as pgm:
        assert pgm.mode == "L" and pgm.format == "PPM"
        assert set(np.asarray(pgm).ravel()) == {0, 205, 254}
    cells, *_ = world._cell_values([9, 2, 9], [6.4, 3.5, 10.5])
    assert cells.tolist() == [254, 0, 205]
    aisle_col, _ = world.world_to_cell(9, 6.4)
    assert world.free[:, aisle_col].sum() * world.resolution == pytest.approx(2.8)
    assert len(config["cases"]) == 2
    for case in config["cases"]:
        assert world.verify_pose(case["start"], 0.85)["safe"]
        assert world.verify_pose(case["goal"], 0.85)["safe"]

    x, y, z = parse_pcd_xyz(str(files.pcd))
    assert x.dtype == y.dtype == z.dtype == np.dtype("<f4")
    floor = np.isclose(z, -0.92)
    assert floor.sum() == meta["free_cells"] == profile["ground"]["support"]
    assert z.max() == pytest.approx(-0.92 + 2.5)
    values, *_ = world._cell_values(x, y)
    assert np.all(values[floor] == 254)
    assert np.all(values[~floor] == 0)
    rack = (x > 1.4) & (x < 5.6) & (y > 3.0) & (y < 4.0)
    assert z[rack].max() == pytest.approx(-0.92 + 2.2)
    assert profile["schema"] == "n01.map_metadata.v1"
    assert profile["ground"]["map_sha256"] == hashlib.sha256(files.pcd.read_bytes()).hexdigest()
    assert world._cell_values(*profile["ground"]["reference_xy"])[0] == 254
    assert "ground_z_map_m:=-0.92" in stack_command(files)
    assert "rviz:=false" in stack_command(files)
    assert "rviz:=true" in stack_command(files, rviz=True)
    assert f"pgm_path:={files.pgm}" in world_command(config["cases"][0], files)


def test_map_files_relative_and_explicit_metadata_pair(tmp_path):
    inputs = tmp_path / "inputs"
    inputs.mkdir()
    built = build_map(SCENARIOS / "custom_factory_corridor_map.json", inputs, "offline")
    moved_pgm = inputs / "another.pgm"
    moved_meta = inputs / "metadata.json"
    built.pgm.rename(moved_pgm)
    built.meta.rename(moved_meta)
    config = {"map_files": {"pcd": "inputs/offline.pcd", "pgm": "inputs/another.pgm",
                            "meta": "inputs/metadata.json"}}
    location = tmp_path / "scenario.json"
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    files = resolve_scenario_map(config, location, run_dir)
    assert files.pcd.resolve() == built.pcd
    assert files.pgm.resolve() == moved_pgm
    assert files.meta.resolve() == moved_meta
    assert files.pcd.with_suffix(".pgm") == files.pgm
    assert files.pgm.with_suffix(".json") == files.meta
    assert resolve_scenario_map({}, location, run_dir) == DEFAULT_MAP
    with pytest.raises(ValueError, match="either"):
        resolve_scenario_map(dict(config, map_spec="spec.json"), location, run_dir)
    with pytest.raises(ValueError, match="requires"):
        resolve_scenario_map({"map_files": {"pcd": "only"}}, location, run_dir)
    with pytest.raises(ValueError, match="missing"):
        resolve_scenario_map({"map_files": dict(config["map_files"], pgm="missing.pgm")},
                             location, run_dir)


@pytest.mark.parametrize(("field", "value", "match"), [
    ("resolution_m", 0, "resolution_m"),
    ("bounds_xy", [2, 0, 1, 10], "invalid rectangle"),
    ("walls", [[-12, 2, 2, 4]], "outside"),
    ("racks", [{"bounds_xy": [1, 2, 4, 5], "height_m": -1}], "height_m"),
])
def test_map_builder_rejects_invalid_geometry(tmp_path, field, value, match):
    spec = json.loads((SCENARIOS / "custom_factory_corridor_map.json").read_text())
    path = tmp_path / "bad.json"
    path.write_text(json.dumps(dict(spec, **{field: value})))
    with pytest.raises(ValueError, match=match):
        build_map(path, tmp_path / "map")
    assert not (tmp_path / "map").exists()


def test_sweep_covers_parameter_levels():
    cases = json.loads((SCENARIOS / "stage3_robustness_sweep.json").read_text())["cases"]
    assert len(cases) == len({case["id"] for case in cases}) == 16
    obstacles = [case["dynamic_obstacles"][0] for case in cases]
    pedestrian = {(abs(o["vy"]), round(o["x"] - 2.2, 2)) for o in obstacles if "vy" in o
                  and o["kind"] == "pedestrian"}
    agv = {(abs(o["vy"]), round(o["x"] - 2.35, 2)) for o in obstacles if o["kind"] == "agv"}
    assert {speed for speed, _ in pedestrian} == {0.40, 0.55, 0.70, 0.85}
    assert {offset for _, offset in pedestrian} == {-0.25, 0.0, 0.25}
    assert {speed for speed, _ in agv} == {0.35, 0.45, 0.60}
    assert {offset for _, offset in agv} == {-0.20, 0.0, 0.20}
    assert {o["vx"] for o in obstacles if "vx" in o} == {-0.8, -0.5, 0.5, 0.8}


def test_endurance_arguments_and_alternating_round_trips():
    assert endurance.parse_args([]).cycles == 10
    args = endurance.parse_args(["--cycles", "3", "--max-minutes", "0.5"])
    assert (args.cycles, args.max_minutes) == (3, 0.5)
    for flag, value in [("--cycles", "0"), ("--cycles", "1.5"), ("--max-minutes", "nan"),
                        ("--max-minutes", "inf"), ("--max-minutes", "-1")]:
        with pytest.raises(SystemExit) as error:
            endurance.parse_args([flag, value])
        assert error.value.code == 2
    assert "follow_goal_updates:=true" in controller_command("test", follow_updates=True)
    expected = ["pedestrian", None, "agv", None, "pedestrian"]
    for cycle, kind in enumerate(expected, 1):
        north, south = endurance.cycle_missions(cycle)
        assert north["goal"][:2] == south["start"][:2]
        assert south["goal"][:2] == north["start"][:2]
        if kind is None:
            assert north["dynamic_obstacles"] == south["dynamic_obstacles"] == []
        else:
            outgoing, returning = [mission["dynamic_obstacles"][0] for mission in (north, south)]
            assert outgoing["kind"] == returning["kind"] == kind
            assert outgoing["vy"] < 0 < returning["vy"]
            assert "trigger_robot_y_min" in outgoing and "trigger_robot_y_max" in returning


def test_southbound_obstacle_arms_on_maximum_y():
    world = MapWorld.__new__(MapWorld)
    obstacle = DynamicObstacle("pedestrian", 2.2, 8.425, vy=0.55, trigger_robot_y_max=13.425)
    world.obstacles = [obstacle]
    assert not world.update_triggers(2.2, 14.5, 2.0)
    assert not obstacle.active(2.0)
    assert world.update_triggers(2.2, 13.4, 3.0)
    assert obstacle.active(3.0)
    assert obstacle.pose_at(4.0)[:2] == pytest.approx((2.2, 8.975))


def test_stale_arrival_status_does_not_advance_endurance(monkeypatch, tmp_path):
    observer = SimpleNamespace(world={}, execution={"state": "ARRIVED", "goal_id": 17})
    actions = iter((None, 18))
    observed_goals = []

    def spin_once(_node, timeout_sec):
        goal = next(actions)
        observed_goals.append(goal)
        if goal:
            observer.execution["goal_id"] = goal

    monkeypatch.setattr(endurance.rclpy, "spin_once", spin_once)
    result, _ = _observe_goal({"timeout_s": 3, "expect": {"result": "ARRIVED"}},
                              observer, SimpleNamespace(assert_alive=lambda: None),
                              tmp_path / "stack.log", endurance.time.monotonic(), goal_id=18)
    assert result == "ARRIVED"
    assert observed_goals == [None, 18]


def test_process_snapshot_and_clean_group_shutdown(tmp_path):
    processes = ProcessSet({}, tmp_path)
    root = processes.start("test_group", [sys.executable, "-c", "import time; time.sleep(20)"])
    try:
        snap = endurance.process_snapshot(processes)["test_group"]
        assert snap["alive"]
        member = next(member for member in snap["members"] if member["pid"] == root.pid)
        assert member["rss_mb"] > 0
    finally:
        processes.close()
    assert not processes.live_groups()
    assert root.poll() is not None


def test_endurance_discovery_does_not_start_a_ros_daemon(tmp_path):
    bin_dir = tmp_path / "fake bin"
    bin_dir.mkdir()
    ros2 = bin_dir / "ros2"
    ros2.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    ros2.chmod(0o700)
    env = {"PATH": str(bin_dir)}
    wrapper_dir = tmp_path / "wrapper"
    wrapper_dir.mkdir()
    endurance.configure_direct_discovery(env, wrapper_dir)
    for args, expected in (
        (["node", "list"], ["node", "list", "--no-daemon"]),
        (["launch", "pkg", "launch.py"], ["launch", "pkg", "launch.py"]),
    ):
        result = subprocess.run(["ros2", *args], env=env, check=True, capture_output=True, text=True)
        assert result.stdout.splitlines() == expected
