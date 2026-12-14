"""Serialize simulation traces and case reports."""
import json

from .sim_case_metrics import ASTAR_LIMIT_MS, SPEED_LIMIT_MPS, _astar_stats
from .sim_stack import DOMAIN, RMW

CASE_GROUPS = {
    "TC-01": ("TC-01b", "TC-01c"), "TC-02": ("TC-02",), "TC-03": ("TC-03",),
    "TC-04": ("TC-04",), "TC-05": ("TC-05",), "TC-06": ("TC-06a", "TC-06b"),
}


def write_traces(logs, samples, status_changes):
    logs.mkdir(parents=True, exist_ok=True)
    for name, entries in (("world_state", samples), ("navigation_status", status_changes)):
        with (logs / (name + ".jsonl")).open("w", encoding="utf-8") as stream:
            for entry in entries:
                stream.write(json.dumps(entry, allow_nan=False) + "\n")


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
    lines = ["# N-01 " + ("Stage 2 client contract benchmark" if matrix else f"Stage {report.get('stage', 1)} simulation report"), "",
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
