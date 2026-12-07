"""Run Stage-1 cases against isolated, real, unmodified navigation nodes."""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
from pathlib import Path
import re
import signal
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


class Observer(Node):
    def __init__(self):
        super().__init__("n01_sim_runner_observer")
        self.health = {}
        self.gate = {}
        self.execution = {}
        self.feasibility = {}
        self.world = {}
        self.world_samples = []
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
            setattr(self, field, json.loads(msg.data))
        except (ValueError, TypeError):
            setattr(self, field, {})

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
        for _, process, _ in reversed(self.items):
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 8.0
        for _, process, _ in reversed(self.items):
            try:
                process.wait(timeout=max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + 3.0
        for _, process, stream in reversed(self.items):
            try:
                process.wait(timeout=max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=2.0)
            stream.close()

    def verify_gone(self):
        leftovers = []
        for name, process, _ in self.items:
            try:
                os.killpg(process.pid, 0)
                leftovers.append((name, process.pid))
            except ProcessLookupError:
                pass
        if leftovers:
            raise RuntimeError("leftover domain-216 process groups: " + repr(leftovers))


def _spin_until(node, predicate, timeout, processes):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        processes.assert_alive()
        if predicate():
            return True
    return False


def _parse_planner_metrics(log_path):
    text = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
    values = [float(v) for v in re.findall(r"astar_ms=([0-9]+(?:\.[0-9]+)?)", text)]
    values += [float(v) for v in re.findall(r"\[timing\]\s+astar[^0-9]+([0-9]+(?:\.[0-9]+)?)\s*ms", text)]
    return values, "Applied authoritative offline boundary mask" in text


def _case_result(case, samples, execution, feasibility, duration, planner_log, result):
    goal = case["goal"]
    final_pose = samples[-1].get("pose", case["start"]) if samples else case["start"]
    pos_error = math.hypot(final_pose[0] - goal[0], final_pose[1] - goal[1])
    yaw_error = abs(math.degrees(math.atan2(math.sin(final_pose[2] - goal[2]),
                                            math.cos(final_pose[2] - goal[2]))))
    astar, boundary = _parse_planner_metrics(planner_log)
    speeds = [abs(float(s.get("speed_mps", 0.0))) for s in samples]
    accels = [abs(float(s.get("accel_mps2", 0.0))) for s in samples]
    clearances = [float(s.get("min_clearance_m", float("inf"))) for s in samples]
    metrics = {
        "id": case["id"], "result": result, "duration_s": round(duration, 3),
        "final_pos_err_m": round(pos_error, 4), "final_yaw_err_deg": round(yaw_error, 3),
        "collision_count": max([int(s.get("collision_count", 0)) for s in samples] or [0]),
        "min_clearance_m": round(min(clearances or [0.0]), 4),
        "out_of_boundary_count": sum(1 for s in samples if s.get("out_of_boundary") is True),
        "max_speed_mps": round(max(speeds or [0.0]), 4),
        "max_accel_mps2": round(max(accels or [0.0]), 4),
        "astar_calls": len(astar),
        "astar_p50_ms": round(float(sorted(astar)[len(astar) // 2]), 3) if astar else None,
        "astar_max_ms": round(max(astar), 3) if astar else None,
        "boundary_mask_applied": boundary,
        "execution_state": execution.get("state"),
        "execution_reason": execution.get("reason"),
        "feasibility_reason": feasibility.get("reason"),
    }
    expect = case["expect"]
    metrics["passed"] = bool(
        result == expect["result"] and metrics["collision_count"] == 0
        and metrics["out_of_boundary_count"] == 0
        and metrics["max_speed_mps"] <= float(expect.get("max_speed_mps", 1.0)) + 1e-6
        and (metrics["astar_max_ms"] is None or
             metrics["astar_max_ms"] <= float(expect.get("astar_max_ms", 500.0)))
        and metrics["boundary_mask_applied"])
    return metrics


def run_case(case, env, run_dir):
    world = MapWorld(PGM, META, "/home/demo/lyy/hivecore-navigation/config/n01_latest_footprint.json")
    if case.get("expect", {}).get("result") == "ARRIVED":
        for label in ("start", "goal"):
            check = world.verify_pose(case[label], 0.85)
            if not check["safe"]:
                raise ValueError(f"{case['id']} {label} is not safe: {check}")
    elif world._cell_values([case["goal"][0]], [case["goal"][1]])[0][0] != 205:
        raise ValueError(f"{case['id']} negative goal is not unknown=205")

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
    try:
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
            result = "TIMEOUT"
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
            goal_start = time.monotonic()
            result = None
            while time.monotonic() - goal_start < float(case.get("timeout_s", 90.0)):
                rclpy.spin_once(observer, timeout_sec=0.05)
                if observer.world.get("collision_static") or observer.world.get("collision_dynamic"):
                    result = "COLLISION"
                    break
                if observer.execution.get("state") == "ARRIVED":
                    result = "ARRIVED"
                    break
                processes.assert_alive()
                if case["expect"]["result"] == "REJECTED":
                    moved = math.hypot(observer.world.get("pose", case["start"])[0] - case["start"][0],
                                       observer.world.get("pose", case["start"])[1] - case["start"][1])
                    reason = str(observer.execution.get("reason", "")).lower()
                    if moved < 0.03 and ("boundary" in reason or "blocked" in reason or
                                         "invalid" in reason or "replan" in reason):
                        result = "REJECTED"
                        break
                    if time.monotonic() - goal_start >= float(case.get("rejection_observe_s", 12.0)) and moved < 0.03:
                        result = "REJECTED"
                        break
            result = result or "TIMEOUT"
            if result != case["expect"]["result"]:
                print(f"[n01_sim_run] {case['id']} result={result} "
                      f"feasibility_reason={observer.feasibility.get('reason')!r} "
                      f"execution_reason={observer.execution.get('reason')!r}",
                      file=sys.stderr, flush=True)
        duration = time.monotonic() - started
        samples = list(observer.world_samples) if observer else []
        execution = dict(observer.execution) if observer else {}
        feasibility = dict(observer.feasibility) if observer else {}
    finally:
        if observer is not None:
            observer.destroy_node()
        processes.close()
        processes.verify_gone()
    return _case_result(case, samples, execution, feasibility, duration,
                        logs / "real_stack.log", result)


def _write_reports(report, base):
    (base.with_suffix(".json")).write_text(json.dumps(report, indent=2, sort_keys=True), encoding="utf-8")
    columns = ["id", "result", "passed", "duration_s", "final_pos_err_m", "final_yaw_err_deg",
               "collision_count", "min_clearance_m", "out_of_boundary_count", "max_speed_mps",
               "max_accel_mps2", "astar_calls", "astar_p50_ms", "astar_max_ms", "boundary_mask_applied"]
    lines = ["# N-01 Stage 1 simulation report", "", "| " + " | ".join(columns) + " |",
             "|" + "---|" * len(columns)]
    for row in report["cases"]:
        lines.append("| " + " | ".join(str(row.get(c, "")) for c in columns) + " |")
    lines += ["", f"Overall: **{'PASS' if report['passed'] else 'FAIL'}**", ""]
    base.with_suffix(".md").write_text("\n".join(lines), encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", required=True)
    args = parser.parse_args(argv)
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = DOMAIN
    env["RMW_IMPLEMENTATION"] = RMW
    os.environ.update({"ROS_DOMAIN_ID": DOMAIN, "RMW_IMPLEMENTATION": RMW})
    scenario = json.loads(Path(args.scenario).read_text(encoding="utf-8"))
    REPORT_ROOT.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    run_dir = REPORT_ROOT / (scenario.get("name", "stage1") + "_" + stamp)
    run_dir.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=None)
    results = []
    try:
        for case in scenario["cases"]:
            print(f"[n01_sim_run] starting {case['id']}", flush=True)
            result = run_case(case, env, run_dir)
            results.append(result)
            print(json.dumps(result, sort_keys=True), flush=True)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    report = {"schema": "n01.stage1_sim_report.v1", "scenario": scenario.get("name"),
              "ros_domain_id": 216, "rmw_implementation": RMW, "cases": results,
              "passed": bool(results and all(r["passed"] for r in results))}
    _write_reports(report, run_dir / "report")
    print(str(run_dir / "report.json"))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
