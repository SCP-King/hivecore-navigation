"""Resolve map inputs and coordinate the navigation stack."""
import base64
import json
import math
import os
from pathlib import Path
import time

import rclpy

from .map_builder import MapFiles, build_map, ground_coefficients

DOMAIN = "216"
RMW = "rmw_fastrtps_cpp"
PCD = "/home/demo/lyy/slam_data/maps/mapping_lite_20261203_124615_248/mapping_lite_20261203_124615_248.pcd"
PGM = "/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248/mapping_lite_20261203_124615_248.pgm"
META = "/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248/mapping_lite_20261203_124615_248.json"
DEFAULT_MAP = MapFiles(Path(PCD), Path(PGM), Path(META))
FOOTPRINT = Path("/home/demo/lyy/hivecore-navigation/config/n01_latest_footprint.json")
REPORT_ROOT = Path("/home/demo/lyy/n01_runtime/sim_reports")


def _spin_until(node, predicate, timeout, processes):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        processes.assert_alive()
        if predicate():
            return True
    return False


def resolve_scenario_map(scenario, scenario_path, run_dir):
    """Resolve scenario-relative inputs and provide the stack's same-stem PGM pair."""
    base = Path(scenario_path).resolve().parent
    if "map_spec" in scenario and "map_files" in scenario:
        raise ValueError("choose either map_spec or map_files")
    if "map_spec" in scenario:
        spec = scenario["map_spec"]
        if not isinstance(spec, str) or not spec.strip():
            raise ValueError("map_spec must be a path")
        spec_path = base / spec
        package_prefix = ("src", "n01_sim_harness", "scenarios")
        if not spec_path.is_file() and Path(spec).parts[:3] == package_prefix:
            spec_path = base.joinpath(*Path(spec).parts[3:])
        return build_map(spec_path, run_dir / "custom_map")
    if "map_files" not in scenario:
        return DEFAULT_MAP

    values = scenario["map_files"]
    keys = ("pcd", "pgm", "meta")
    if not isinstance(values, dict) or any(
            not isinstance(values.get(key), str) or not values[key].strip() for key in keys):
        raise ValueError("map_files requires pcd, pgm and meta paths")
    files = MapFiles(*((base / values[key]).resolve() for key in keys))
    for path in (files.pcd, files.pgm, files.meta):
        if not path.is_file():
            raise ValueError(f"map file missing: {path}")

    # The static-map node checks the exporter directory before the PCD's
    # directory. Stage only when its actual companion would differ.
    candidates = [
        files.pcd.parent.parent.parent / "occupancy_grid_maps" / files.pcd.stem / f"{files.pcd.stem}.pgm",
        files.pcd.parent.parent / "occupancy_grid_maps" / files.pcd.stem / f"{files.pcd.stem}.pgm",
        files.pcd.parent.parent.parent / "occupancy_grid_maps" / f"{files.pcd.stem}.pgm",
        files.pcd.parent.parent / "occupancy_grid_maps" / f"{files.pcd.stem}.pgm",
        files.pcd.with_suffix(".pgm"),
    ]
    companion = next((path for path in candidates
                      if path.is_file() and path.with_suffix(".json").is_file()), None)
    if (companion is not None and companion.resolve() == files.pgm
            and companion.with_suffix(".json").resolve() == files.meta):
        return files
    directory = (run_dir / "custom_map").resolve()
    directory.mkdir()
    stem = files.pcd.stem
    staged = MapFiles(directory / f"{stem}.pcd", directory / f"{stem}.pgm",
                      directory / f"{stem}.json")
    for link, target in zip((staged.pcd, staged.pgm, staged.meta), (files.pcd, files.pgm, files.meta)):
        link.symlink_to(target)
    profile = files.pcd.with_suffix(".pcd.n01.json")
    if profile.is_file():
        staged.pcd.with_suffix(".pcd.n01.json").symlink_to(profile)
    return staged


def stack_command(files, rviz=False):
    a, b, c = ground_coefficients(json.loads(files.meta.read_text(encoding="utf-8")))
    return ["ros2", "launch", "n01_live_navigation", "live_scan.launch.py",
            "use_sim_time:=false", "map_mode:=offline", f"pcd_path:={files.pcd}",
            "pcd_map_frame_asserted:=true", "start_scan_bridge:=false",
            f"rviz:={str(rviz).lower()}", "navigation_speed_mps:=0.4", "use_urdf_footprint:=false",
            f"ground_z_map_m:={c}", f"ground_slope_x:={a}", f"ground_slope_y:={b}",
            f"map_id:={files.pcd.stem}"]


def world_command(case, files):
    encoded = base64.b64encode(json.dumps(case, separators=(",", ":")).encode()).decode()
    return ["ros2", "run", "n01_sim_harness", "sim_world_node", "--ros-args",
            "-p", "case_json_b64:=" + encoded, "-p", f"pgm_path:={files.pgm}",
            "-p", f"metadata_path:={files.meta}"]


def scenario_cases(scenario):
    """Apply scenario-wide sensor defaults with per-case overrides."""
    lidar = scenario.get("lidar", {})
    defaults = {key: scenario[key] for key in ("drift_std_m", "localization_jitter_tau_s")
                if key in scenario}
    return [
        defaults | case | ({"lidar": lidar | case.get("lidar", {})} if lidar else {})
        for case in scenario["cases"]
    ]


def controller_command(task_id, follow_updates=False):
    navigation_cfg = ("/home/demo/lyy/hivecore-navigation/install/n01_live_navigation/"
                      "share/n01_live_navigation/config/navigation.yaml")
    command = ["ros2", "run", "scan_planner", "n01_navigation_controller",
            "--ros-args", "--params-file", navigation_cfg, "-p", "enabled:=true",
            "-p", "task_id:=" + task_id, "-p", f"follow_goal_updates:={str(follow_updates).lower()}",
            "-p", "max_speed_mps:=0.4",
            "-p", "max_accel_mps2:=0.25", "-p", "max_yaw_rate_radps:=0.34"]
    if os.environ.get("N01_RESEARCH_TELEMETRY") == "1":
        command.extend(["-p", "research_telemetry_enabled:=true"])
    return command


def wait_for_stack(observer, processes, startup_timeout, remaining=lambda: math.inf):
    if not _spin_until(observer, lambda: observer.health.get("navigation_ready") is True,
                       min(startup_timeout, remaining()), processes):
        return False
    # Wait for discovery before sending a volatile goal.
    if not _spin_until(observer, lambda: (
            any(i.node_name == "n01_hive2_trajectory_monitor" for i in
                observer.get_subscriptions_info_by_topic("/n01/live_navigation/goal_gated"))
            and any(i.node_name == "n01_live_scan_goal_gate" for i in
                    observer.get_publishers_info_by_topic("/n01/live_navigation/goal_gated"))
            and observer.goal_pub.get_subscription_count() > 0),
            min(10.0, remaining()), processes):
        raise RuntimeError("goal gate/trajectory monitor DDS match not discovered")
    if not _spin_until(observer, lambda: (
            observer.last_occupancy_mono is not None
            and time.monotonic() - observer.last_occupancy_mono < 1.0),
            min(15.0, remaining()), processes):
        raise RuntimeError("fresh /grid_map/occupancy not received; feasibility_reason="
                           + repr(observer.feasibility.get("reason")))
    return True


def submit_goal(observer, processes, goal, remaining=lambda: math.inf):
    issued = time.monotonic()
    goal_id = observer.publish_goal(goal)
    if not _spin_until(observer, lambda: (
            observer.gate_event_mono is not None and observer.gate_event_mono >= issued),
            min(3.0, remaining()), processes):
        raise RuntimeError("real goal gate did not evaluate scenario goal")
    if not observer.gate_event.get("accepted"):
        raise RuntimeError("real goal gate rejected scenario goal: "
                           + str(observer.gate_event.get("reason")))
    for _ in range(48):
        if remaining() <= 0:
            break
        observer.replay_approved_goal()
        if _spin_until(observer,
                       lambda: int(observer.feasibility.get("goal_id", 0) or 0) == goal_id,
                       min(0.25, remaining()), processes):
            return goal_id
    raise RuntimeError("trajectory monitor did not acknowledge approved goal ID")
