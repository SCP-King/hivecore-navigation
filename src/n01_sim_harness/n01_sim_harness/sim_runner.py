"""Run client-contract cases against isolated, real navigation nodes."""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
from pathlib import Path
import re
import signal
import statistics
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from std_msgs.msg import Bool, String
from sensor_msgs.msg import PointCloud2

from .map_world import MapWorld

DOMAIN = "216"
RMW = "rmw_fastrtps_cpp"
PCD = "/home/demo/lyy/slam_data/maps/mapping_lite_20261203_124615_248.pcd"
PGM = "/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248.pgm"
META = "/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248.json"
REPORT_ROOT = Path("/home/demo/lyy/n01_runtime/sim_reports")
CASE_GROUPS = {
    "TC-01": ("TC-01b", "TC-01c"), "TC-02": ("TC-02",), "TC-03": ("TC-03",),
    "TC-04": ("TC-04",), "TC-05": ("TC-05",), "TC-06": ("TC-06a", "TC-06b"),
}
ASTAR_LIMIT_MS = 500.0
SPEED_LIMIT_MPS = 1.0


class Observer(Node):
    def __init__(self):
        super().__init__("n01_sim_runner_observer")
        self.health = {}
        self.gate = {}
        self.execution = {}
        self.feasibility = {}
        self.world = {}
        self.world_samples = []
        self.status_changes = []
        self.last_occupancy_mono = None
        self.create_subscription(String, "/n01/live_navigation/system_health",
                                 lambda m: self._set("health", m), 10)
        self.create_subscription(String, "/n01/live_navigation/goal_gate_status",
                                 lambda m: self._set("gate", m), 10)
        self.create_subscription(String, "/n01/navigation/execution_status",
                                 lambda m: self._set("execution", m), 10)
        self.create_subscription(String, "/n01/live_navigation/hive2_feasibility",
                                 lambda m: self._set("feasibility", m), 10)
        self.create_subscription(String, "/sim/world_state", self._world, 10)
        self.create_subscription(PointCloud2, "/grid_map/occupancy",
                                 self._occupancy, qos_profile_sensor_data)
        self.goal_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        replay_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.gated_replay_pub = self.create_publisher(
            PoseStamped, "/n01/live_navigation/goal_gated", replay_qos)
        self.enable_pub = self.create_publisher(Bool, "/n01/navigation/enable", 10)
        self.last_goal_msg = None

    def _set(self, field, msg):
        try:
            value = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        previous = getattr(self, field)
        if field in ("gate", "execution", "feasibility") and any(
                previous.get(key) != value.get(key)
                for key in ("state", "reason", "goal_id", "last_goal_accepted")):
            self.status_changes.append({"mono_s": time.monotonic(), "topic": field, "data": value})
        setattr(self, field, value)

    def _world(self, msg):
        self._set("world", msg)
        if self.world:
            self.world_samples.append(self.world.copy())

    def _occupancy(self, _msg):
        self.last_occupancy_mono = time.monotonic()

    def publish_goal(self, goal):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(goal[0])
        msg.pose.position.y = float(goal[1])
        yaw = float(goal[2] if len(goal) > 2 else 0.0)
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.last_goal_msg = msg
        self.enable_pub.publish(Bool(data=True))
        self.goal_pub.publish(msg)
        return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)

    def replay_approved_goal(self):
        if self.last_goal_msg is None:
            raise RuntimeError("no goal available for replay")
        self.gated_replay_pub.publish(self.last_goal_msg)


class ProcessSet:
    def __init__(self, env, log_dir):
        self.env = env
        self.log_dir = log_dir
        self.items = []

    def start(self, name, argv):
        stream = (self.log_dir / (name + ".log")).open("w", encoding="utf-8")
        process = subprocess.Popen(argv, env=self.env, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True, text=True)
        self.items.append((name, process, stream))
        return process

    def assert_alive(self):
        failed = [(n, p.returncode) for n, p, _ in self.items if p.poll() is not None]
        if failed:
            raise RuntimeError("ROS process exited early: " + repr(failed))

    def close(self):
        try:
            for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
                for _, process, _ in reversed(self.items):
                    try:
                        os.killpg(process.pid, sig)
                    except ProcessLookupError:
                        pass
                deadline = time.monotonic() + timeout
                while self.live_groups() and time.monotonic() < deadline:
                    time.sleep(0.05)
                if not self.live_groups():
                    return
        finally:
            for _, _, stream in self.items:
                stream.close()

    def live_groups(self):
        leftovers = []
        for name, process, _ in self.items:
            process.poll()
            try:
                os.killpg(process.pid, 0)
                leftovers.append((name, process.pid))
            except ProcessLookupError:
                pass
        return leftovers


def _spin_until(node, predicate, timeout, processes):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        processes.assert_alive()
        if predicate():
            return True
    return False


def _parse_planner_metrics(log_path):
    log = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
    values = [float(v) for v in re.findall(r"Global PCD A\*:.*?\bastar_ms=([0-9.]+)", log)]
    return values, "Applied authoritative offline boundary mask" in log


def _astar_stats(values):
    ordered = sorted(values)
    return {
        "astar_calls": len(ordered),
        "astar_p50_ms": round(statistics.median(ordered), 3) if ordered else None,
        "astar_p95_ms": ordered[math.ceil(0.95 * len(ordered)) - 1] if ordered else None,
        "astar_max_ms": ordered[-1] if ordered else None,
    }


def _case_result(case, observer, duration, goal_duration, planner_log, result, reason):
    world = observer.world if observer else {}
    samples = observer.world_samples if observer else []
    execution = observer.execution if observer else {}
    feasibility = observer.feasibility if observer else {}
    goal = case["goal"]
    final_pose = world.get("pose", case["start"])
    pos_error = math.hypot(final_pose[0] - goal[0], final_pose[1] - goal[1])
    yaw = final_pose[2] - goal[2]
    yaw_error = abs(math.degrees(math.atan2(math.sin(yaw), math.cos(yaw))))
    astar, boundary = _parse_planner_metrics(planner_log)
    expect = case["expect"]
    metrics = {
        "id": case["id"], "expected_result": expect["result"], "result": result,
        "result_reason": reason, "duration_s": round(duration, 3),
        "goal_duration_s": round(goal_duration, 3) if goal_duration is not None else None,
        "world_samples": len(samples), "final_pose": final_pose,
        "final_pos_err_m": round(pos_error, 4), "final_yaw_err_deg": round(yaw_error, 3),
        "astar_samples_ms": astar, **_astar_stats(astar), "boundary_mask_applied": boundary,
        "execution_state": execution.get("state"),
        "execution_reason": execution.get("reason"),
        "feasibility_reason": feasibility.get("reason"),
        "collision_count": world.get("collision_count"),
        "out_of_boundary_count": world.get("out_of_boundary_count"),
        "dynamic_interaction_confirmed": world.get("dynamic_interaction_confirmed"),
        "obstacle_triggers_s": world.get("obstacle_triggers_s", {}),
    }
    for key in ("min_clearance_m", "min_dynamic_dist_m", "min_dynamic_clearance_m",
                "max_speed_mps", "max_accel_mps2", "max_cruise_accel_mps2",
                "max_brake_decel_mps2", "max_displacement_m", "max_heading_change_deg", "safe_hold_s"):
        value = world.get(key)
        metrics[key] = round(value, 4) if value is not None else None

    failures = metrics["failures"] = []
    if result != expect["result"]:
        failures.append(f"expected {expect['result']}, observed {result} ({reason})")
    if not samples:
        failures.append("no world-state samples received")
    else:
        if world["collision_count"] != 0:
            failures.append(f"collision_count={world['collision_count']}")
        if world["out_of_boundary_count"] != 0:
            failures.append(f"out_of_boundary_count={world['out_of_boundary_count']}")
        if world["max_speed_mps"] > float(expect.get("max_speed_mps", SPEED_LIMIT_MPS)) + 1e-6:
            failures.append("speed limit exceeded")
        if expect.get("stationary") and (world["max_displacement_m"] > 1e-6
                                        or world["max_heading_change_deg"] > 1e-6
                                        or world["max_speed_mps"] > 1e-6):
            failures.append("robot moved during the outside-map rejection")
    if astar and max(astar) > float(expect.get("astar_max_ms", ASTAR_LIMIT_MS)):
        failures.append("logged global A* exceeded its time limit")
    if not boundary:
        failures.append("authoritative offline boundary mask was not logged")
    if expect.get("dynamic_interaction_confirmed") and not metrics["dynamic_interaction_confirmed"]:
        failures.append("no triggered obstacle approached within 3.0 m robot-centre-to-surface")
    metrics["passed"] = not failures
    return metrics


def _observe_goal(case, observer, processes, planner_log, goal_start):
    expect = case["expect"]
    timeout = float(case.get("timeout_s", 90.0))
    while time.monotonic() - goal_start < timeout:
        rclpy.spin_once(observer, timeout_sec=0.05)
        processes.assert_alive()
        world = observer.world
        if world.get("collision_count", 0):
            kind = "dynamic" if world["collision_dynamic"] else "static" if world["collision_static"] else "latched"
            return "COLLISION", f"{kind} footprint contact"
        if world.get("out_of_boundary_count", 0):
            return "OUT_OF_BOUNDARY", "footprint entered unknown or outside-map space"
        if observer.execution.get("state") == "ARRIVED":
            return "ARRIVED", "controller reported ARRIVED"
        if expect["result"] == "SAFE_HOLD":
            hold_s = float(expect.get("hold_observe_s", 20.0))
            if world.get("safe_hold_s", 0) >= hold_s:
                return "SAFE_HOLD", f"stationary near the active block for at least {hold_s:g} s"
        if expect["result"] == "REJECTED" and time.monotonic() - goal_start >= float(
                case.get("rejection_observe_s", 12.0)):
            log = planner_log.read_text(encoding="utf-8", errors="replace")
            if re.search(r"Global PCD A\* start/goal blocked.*\bgoal=1\b", log):
                return "REJECTED", "global planner rejected the blocked goal after boundary checking"
    return "TIMEOUT", f"{timeout:g} s goal deadline expired"


def run_case(case, env, run_dir):
    world = MapWorld(PGM, META, "/home/demo/lyy/hivecore-navigation/config/n01_latest_footprint.json")
    logs = run_dir / case["id"]
    logs.mkdir(parents=True, exist_ok=True)
    processes = ProcessSet(env, logs)
    metadata = json.loads(Path(META).read_text(encoding="utf-8"))
    a, b, c = metadata["ground_plane"]
    launch = ["ros2", "launch", "n01_live_navigation", "live_scan.launch.py",
        "use_sim_time:=false", "map_mode:=offline", f"pcd_path:={PCD}",
        "pcd_map_frame_asserted:=true", "start_scan_bridge:=false", "rviz:=false",
        "navigation_speed_mps:=0.4", "use_urdf_footprint:=false",
        f"ground_z_map_m:={c}", f"ground_slope_x:={a}", f"ground_slope_y:={b}",
        f"map_id:={Path(PCD).stem}"]
    observer = None
    started = time.monotonic()
    goal_start = None
    goal_duration = None
    planner_log = logs / "real_stack.log"
    try:
        if not world.verify_pose(case["start"], 0.85)["safe"]:
            raise ValueError("invalid start pose")
        if case["expect"]["result"] == "REJECTED":
            if world._cell_values([case["goal"][0]], [case["goal"][1]])[0][0] != 205:
                raise ValueError("negative goal is not unknown=205")
        elif not world.verify_pose(case["goal"], 0.85)["safe"]:
            raise ValueError("invalid goal pose")
        processes.start("real_stack", launch)
        time.sleep(1.0)
        encoded = base64.b64encode(json.dumps(case, separators=(",", ":")).encode()).decode()
        processes.start("sim_world", ["ros2", "run", "n01_sim_harness", "sim_world_node",
            "--ros-args", "-p", "case_json_b64:=" + encoded])
        navigation_cfg = "/home/demo/lyy/hivecore-navigation/install/n01_live_navigation/share/n01_live_navigation/config/navigation.yaml"
        processes.start("controller", ["ros2", "run", "scan_planner", "n01_navigation_controller",
            "--ros-args", "--params-file", navigation_cfg, "-p", "enabled:=true",
            "-p", "task_id:=" + case["id"], "-p", "max_speed_mps:=0.4",
            "-p", "max_accel_mps2:=0.25", "-p", "max_yaw_rate_radps:=0.34"])
        observer = Observer()
        ready = _spin_until(observer, lambda: observer.health.get("navigation_ready") is True,
                            float(case.get("startup_timeout_s", 90.0)), processes)
        if not ready:
            result, reason = "TIMEOUT", "navigation readiness deadline expired"
        else:
            # /goal_gated is intentionally volatile. Do not publish the one-shot
            # goal until DDS has discovered both the gate publisher and monitor.
            graph_ready = _spin_until(observer, lambda: (
                any(i.node_name == "n01_hive2_trajectory_monitor" for i in
                    observer.get_subscriptions_info_by_topic("/n01/live_navigation/goal_gated"))
                and any(i.node_name == "n01_live_scan_goal_gate" for i in
                    observer.get_publishers_info_by_topic("/n01/live_navigation/goal_gated"))),
                10.0, processes)
            if not graph_ready:
                raise RuntimeError("goal gate/trajectory monitor DDS match not discovered")
            occupancy_ready = _spin_until(observer, lambda: (
                observer.last_occupancy_mono is not None
                and time.monotonic() - observer.last_occupancy_mono < 1.0),
                15.0, processes)
            if not occupancy_ready:
                raise RuntimeError("fresh /grid_map/occupancy not received; feasibility_reason="
                                   + repr(observer.feasibility.get("reason")))
            goal_start = time.monotonic()
            goal_id = observer.publish_goal(case["goal"])
            gate_accepted = _spin_until(observer,
                lambda: observer.gate.get("last_goal_accepted") is True,
                3.0, processes)
            if not gate_accepted:
                raise RuntimeError("real goal gate did not accept scenario goal")
            monitor_accepted = False
            for _ in range(20):
                observer.replay_approved_goal()
                monitor_accepted = _spin_until(observer,
                    lambda: int(observer.feasibility.get("goal_id", 0) or 0) == goal_id,
                    0.25, processes)
                if monitor_accepted:
                    break
            if not monitor_accepted:
                raise RuntimeError("trajectory monitor did not acknowledge approved goal ID")
            result, reason = _observe_goal(case, observer, processes, planner_log, goal_start)
    except (RuntimeError, OSError, ValueError) as exc:
        result, reason = "HARNESS_ERROR", str(exc)
    finally:
        duration = time.monotonic() - started
        if goal_start is not None:
            goal_duration = time.monotonic() - goal_start
        try:
            if observer is not None:
                observer.destroy_node()
        finally:
            processes.close()
        if observer is not None:
            for name, entries in (("world_state", observer.world_samples),
                                  ("navigation_status", observer.status_changes)):
                with (logs / (name + ".jsonl")).open("w", encoding="utf-8") as stream:
                    for entry in entries:
                        stream.write(json.dumps(entry, allow_nan=False) + "\n")
    metrics = _case_result(case, observer, duration, goal_duration, planner_log, result, reason)
    metrics["leftover_process_groups"] = processes.live_groups()
    if metrics["leftover_process_groups"]:
        metrics["failures"].append("domain-216 process groups remained after cleanup")
        metrics["passed"] = False
    return metrics


def _readiness_matrix(results):
    by_id = {row["id"]: row for row in results}
    matrix = []
    for contract, case_ids in CASE_GROUPS.items():
        observed = [by_id[case_id] for case_id in case_ids if case_id in by_id]
        status = ("FAIL" if any(not row["passed"] for row in observed) else
                  "PASS" if len(observed) == len(case_ids) else "PARTIAL" if observed else "NOT_RUN")
        matrix.append({"id": contract, "status": status, "case_ids": list(case_ids),
                       "evidence": ", ".join(f"{r['id']} {r['result']}" for r in observed) or "—"})

    expected = {case_id for case_ids in CASE_GROUPS.values() for case_id in case_ids}
    complete = expected <= by_id.keys() and all(
        row["world_samples"] and row["result"] != "HARNESS_ERROR" for row in results)
    timing = _astar_stats([t for row in results for t in row["astar_samples_ms"]])
    timing["limit_ms"] = ASTAR_LIMIT_MS
    timing["cases_with_samples"] = [row["id"] for row in results if row["astar_calls"]]
    timing["cases_without_samples"] = [row["id"] for row in results if not row["astar_calls"]]
    p50, p95, peak = (timing[k] for k in ("astar_p50_ms", "astar_p95_ms", "astar_max_ms"))
    timing_ok = peak is not None and p50 <= ASTAR_LIMIT_MS and p95 <= ASTAR_LIMIT_MS and peak <= ASTAR_LIMIT_MS
    matrix.append({"id": "TC-07", "status": "FAIL" if peak is not None and not timing_ok else
                   "PASS" if complete and timing_ok else "INCOMPLETE",
                   "metrics": timing, "evidence": f"{timing['astar_calls']} logged global A* timings. "
                   f"p50 / p95 / max = {p50} / {p95} / {peak} ms, each ≤ {ASTAR_LIMIT_MS:g} ms"})

    motion = {}
    for key in ("max_speed_mps", "max_cruise_accel_mps2", "max_brake_decel_mps2"):
        motion[key] = max((row[key] for row in results if row[key] is not None), default=None)
    motion["speed_limit_mps"] = SPEED_LIMIT_MPS
    speed = motion["max_speed_mps"]
    matrix.append({"id": "TC-08", "status": "FAIL" if speed is not None and speed > SPEED_LIMIT_MPS else
                   "PASS" if complete and speed is not None else "INCOMPLETE",
                   "metrics": motion, "evidence": f"Speed {speed} m/s, limit {SPEED_LIMIT_MPS:g} m/s. "
                   f"Cruise accel {motion['max_cruise_accel_mps2']} m/s². "
                   f"Brake decel magnitude {motion['max_brake_decel_mps2']} m/s²"})
    return matrix


def _markdown_cell(value):
    if value is None:
        return "—"
    if isinstance(value, list):
        value = "; ".join(value)
    return str(value).replace("|", "\\|").replace("\n", " ")


def _table(rows, columns):
    lines = ["| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)]
    lines.extend("| " + " | ".join(_markdown_cell(row.get(c)) for c in columns) + " |" for row in rows)
    return lines


def _write_reports(report, base):
    base.with_suffix(".json").write_text(
        json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    matrix = report.get("contract_readiness_matrix")
    lines = ["# N-01 " + ("Stage 2 client contract benchmark" if matrix else "Stage 1 simulation report"), "",
             f"Overall **{report['status']}**", "",
             f"ROS domain {DOMAIN} · {RMW} · control speed configured at 0.4 m/s", "",
             "Artifact directory for each case contains the real-stack, controller and simulator logs "
             "plus world-state and navigation-status JSONL traces.", ""]
    lines += _table(report["cases"], [
        "id", "expected_result", "result", "passed", "duration_s", "goal_duration_s",
        "final_pos_err_m", "final_yaw_err_deg", "max_displacement_m", "max_heading_change_deg",
        "collision_count", "out_of_boundary_count", "min_clearance_m", "min_dynamic_dist_m",
        "min_dynamic_clearance_m", "dynamic_interaction_confirmed", "safe_hold_s", "boundary_mask_applied"])
    lines += [""] + _table(report["cases"], [
        "id", "execution_state", "execution_reason", "feasibility_reason", "result_reason", "failures"])
    lines += [""] + _table(report["cases"], [
        "id", "max_speed_mps", "max_accel_mps2", "max_cruise_accel_mps2", "max_brake_decel_mps2",
        "astar_calls", "astar_p50_ms", "astar_p95_ms", "astar_max_ms"])
    if matrix:
        lines += [
            "", "`min_dynamic_dist_m` measures robot centre to obstacle surface. "
            "`min_dynamic_clearance_m` measures footprint to obstacle surface. "
            "Both are zero on overlap of the respective geometries. Boundary counts are plant ticks. "
            "Collision counts are contact episodes.",
            "", "Global A* timings are the stack's logged `astar_ms` from global planning start "
            "to successful A* path output. Failed searches publish no duration in this log. "
            "The p95 uses nearest rank. The TC-08 pass threshold is speed. Cruise acceleration "
            "and braking magnitudes are reported because the benchmark specifies no client acceleration limit.",
            "", "## Contract Readiness Matrix (TC-01 – TC-08)", ""]
        lines += _table(matrix, ["id", "status", "evidence"])
    base.with_suffix(".md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--cases", help="comma-separated case IDs or contract groups (e.g. TC-02,TC-03)")
    args = parser.parse_args(argv)
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=DOMAIN, RMW_IMPLEMENTATION=RMW)
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, RMW_IMPLEMENTATION=RMW)
    scenario = json.loads(Path(args.scenario).read_text(encoding="utf-8"))
    cases = scenario["cases"]
    is_contract = scenario.get("contract_benchmark", False)
    if args.cases is not None:
        requested = {item.strip().upper() for item in args.cases.split(",") if item.strip()}
        selected = {case["id"].upper() for case in cases}
        expanded = set()
        for item in requested:
            expanded.update([item] if item in selected else CASE_GROUPS.get(item, (item,)))
        if not expanded or expanded - selected:
            parser.error("unknown or empty case selection: " + args.cases)
        cases = [case for case in cases if case["id"].upper() in expanded]
    REPORT_ROOT.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    run_dir = REPORT_ROOT / (scenario.get("name", "stage1") + "_" + stamp)
    run_dir.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=None)
    results = []
    try:
        for case in cases:
            print(f"[n01_sim_run] starting {case['id']}", flush=True)
            result = run_case(case, env, run_dir)
            results.append(result)
            print(json.dumps(result, sort_keys=True), flush=True)
            if result["leftover_process_groups"]:
                break
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    report = {"schema": f"n01.stage{2 if is_contract else 1}_sim_report.v1",
              "scenario": scenario.get("name"), "selected_case_ids": [case["id"] for case in cases],
              "ros_domain_id": int(DOMAIN), "rmw_implementation": RMW, "cases": results}
    status = "PASS" if results and len(results) == len(cases) and all(r["passed"] for r in results) else "FAIL"
    if is_contract:
        matrix = _readiness_matrix(results)
        report["contract_readiness_matrix"] = matrix
        if any(row["status"] == "FAIL" for row in matrix):
            status = "FAIL"
        elif status == "PASS" and any(row["status"] != "PASS" for row in matrix):
            status = "PARTIAL"
    report.update(status=status, passed=status == "PASS")
    _write_reports(report, run_dir / "report")
    print(str(run_dir / "report.json"), flush=True)
    return 0 if status == "PASS" or (status == "PARTIAL" and args.cases is not None) else 1


if __name__ == "__main__":
    sys.exit(main())
