"""Compute case results from navigation observations and planner logs."""
import math
import re
import statistics

ASTAR_LIMIT_MS = 500.0
SPEED_LIMIT_MPS = 1.0


def _parse_planner_metrics(log_path):
    log = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
    return _planner_metrics(log)


def _planner_metrics(log):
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
