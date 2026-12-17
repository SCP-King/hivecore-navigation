"""Run client-contract cases against isolated, real navigation nodes."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import sys
import time

import rclpy

from .map_world import DynamicObstacle, MapWorld
from .process_set import ProcessSet
from .rviz_video_recorder import Rviz3DRecorder
from .sim_case_metrics import _case_result
from .sim_observer import Observer
from .sim_reports import CASE_GROUPS, _readiness_matrix, _write_reports, write_traces
from .sim_stack import (
    DEFAULT_MAP, DOMAIN, FOOTPRINT, REPORT_ROOT, RMW, controller_command,
    resolve_scenario_map, scenario_cases, stack_command, submit_goal, wait_for_stack, world_command,
)


def _observe_goal(case, observer, processes, planner_log, goal_start, goal_id=None, *, recorder=None):
    expect = case["expect"]
    timeout = float(case.get("timeout_s", 90.0))
    while time.monotonic() - goal_start < timeout:
        rclpy.spin_once(observer, timeout_sec=0.05)
        processes.assert_alive()
        if recorder is not None:
            recorder.assert_alive()
        world = observer.world
        if world.get("collision_count", 0):
            kind = "dynamic" if world["collision_dynamic"] else "static" if world["collision_static"] else "latched"
            return "COLLISION", f"{kind} footprint contact"
        if world.get("out_of_boundary_count", 0):
            return "OUT_OF_BOUNDARY", "footprint entered unknown or outside-map space"
        if (observer.execution.get("state") == "ARRIVED"
                and (goal_id is None or observer.execution.get("goal_id") == goal_id)):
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


def run_case(case, env, run_dir, files=DEFAULT_MAP, rviz=False, *, record_3d_video=False):
    logs = run_dir / case["id"]
    logs.mkdir(parents=True, exist_ok=True)
    processes = ProcessSet(env, logs)
    observer = None
    recorder = None
    started = time.monotonic()
    goal_start = None
    goal_duration = None
    planner_log = logs / "real_stack.log"
    try:
        world = MapWorld(files.pgm, files.meta, FOOTPRINT, footprint_mode=case.get("footprint_mode", "json"))
        if not world.verify_pose(case["start"], 0.85)["safe"]:
            raise ValueError("invalid start pose")
        if case["expect"]["result"] == "REJECTED":
            if world._cell_values([case["goal"][0]], [case["goal"][1]])[0][0] != 205:
                raise ValueError("negative goal is not unknown=205")
        elif not world.verify_pose(case["goal"], 0.85)["safe"]:
            raise ValueError("invalid goal pose")
        stack = stack_command(files, rviz and not record_3d_video)
        if case.get("use_urdf_footprint") is True:
            stack[stack.index("use_urdf_footprint:=false")] = "use_urdf_footprint:=true"
        processes.start("real_stack", stack)
        time.sleep(1.0)
        processes.start("sim_world", world_command(case, files))
        processes.start("controller", controller_command(case["id"]))
        observer = Observer()
        if not wait_for_stack(observer, processes, float(case.get("startup_timeout_s", 90.0))):
            result, reason = "TIMEOUT", "navigation readiness deadline expired"
        else:
            if record_3d_video:
                actors = map(DynamicObstacle.from_dict, case.get("dynamic_obstacles", []))
                r3_names = [actor.name for actor in actors if actor.urdf_model == "r3"]
                recorder = Rviz3DRecorder(r3_names, logs / "viz_3d" / f"{case['id']}_3d.mp4", env=env)
                recorder.start()
            # Optional research control for cold-start timing, outside goal latency.
            if case.get("research_warmup_s", 0) > 0:
                until = time.monotonic() + case["research_warmup_s"]
                while time.monotonic() < until:
                    rclpy.spin_once(observer, timeout_sec=0.05)
                    processes.assert_alive()
            goal_start = time.monotonic()
            goal_id = submit_goal(observer, processes, case["goal"])
            result, reason = _observe_goal(case, observer, processes, planner_log, goal_start, goal_id,
                                           recorder=recorder)
    except (RuntimeError, OSError, ValueError) as exc:
        result, reason = "HARNESS_ERROR", str(exc)
    finally:
        duration = time.monotonic() - started
        if goal_start is not None:
            goal_duration = time.monotonic() - goal_start
        try:
            if recorder is not None:
                recorder.stop()
        finally:
            try:
                if observer is not None:
                    observer.destroy_node()
            finally:
                processes.close()
        if observer is not None:
            write_traces(logs, observer.world_samples, observer.status_changes)
    metrics = _case_result(case, observer, duration, goal_duration, planner_log, result, reason)
    metrics["dynamic_obstacles"] = case.get("dynamic_obstacles", [])
    metrics["leftover_process_groups"] = processes.live_groups()
    if recorder is not None:
        metrics["leftover_process_groups"].extend(recorder.processes.live_groups())
    if metrics["leftover_process_groups"]:
        metrics["failures"].append("domain-216 process groups remained after cleanup")
        metrics["passed"] = False
    return metrics


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--cases", help="comma-separated case IDs or contract groups (e.g. TC-02,TC-03)")
    parser.add_argument("--rviz", action="store_true", help="Launch RViz alongside the real stack")
    parser.add_argument("--record-3d-video", action="store_true",
                        help="Record a 3D RViz MP4 in each case directory")
    args = parser.parse_args(argv)
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=DOMAIN, RMW_IMPLEMENTATION=RMW)
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, RMW_IMPLEMENTATION=RMW)
    scenario = json.loads(Path(args.scenario).read_text(encoding="utf-8"))
    cases = scenario_cases(scenario)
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
    try:
        files = resolve_scenario_map(scenario, args.scenario, run_dir)
    except (OSError, TypeError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    rclpy.init(args=None)
    results = []
    try:
        for case in cases:
            print(f"[n01_sim_run] starting {case['id']}", flush=True)
            result = run_case(case, env, run_dir, files, args.rviz,
                              record_3d_video=args.record_3d_video)
            results.append(result)
            print(json.dumps(result, sort_keys=True), flush=True)
            if result["leftover_process_groups"]:
                break
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    stage = scenario.get("stage", 2 if is_contract else 1)
    report = {"schema": f"n01.stage{stage}_sim_report.v1", "stage": stage,
              "map_pgm": str(files.pgm), "map_meta": str(files.meta), "map_pcd": str(files.pcd),
              "footprint_vertices_base_link_m": json.loads(FOOTPRINT.read_text(encoding="utf-8"))[
                  "footprint_vertices_base_link_m"],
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
