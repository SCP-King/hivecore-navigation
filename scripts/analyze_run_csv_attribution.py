#!/usr/bin/env python3
"""Attribute command intervals [row, next row) without inferring robot motion."""
import argparse
import csv
import json
import math
import statistics
from collections import Counter
from datetime import datetime
from pathlib import Path

DEFAULT_GLOBS = ["run_20261215_*point*.csv", "run_20261216_*point*.csv"]
FEEDBACK, SAFETY, WHEEL, NORMAL, UNKNOWN = BUCKETS = (
    "localization_feedback", "obstacle_block_safety", "wheel_align_or_steering",
    "normal_motion_or_arrival", "undetermined",
)
LIMITED, NOMINAL, TRANSLATION = DETAILS = (
    "steering_limited_rotation", "nominal_rotation", "steering_throttled_translation",
)
EVENTS = {
    "WAITING_FOR_REPLAN": "has_waiting_replan",
    "REVERSING": "has_reversing",
    "WAITING_FOR_FEEDBACK": "has_waiting_feedback",
    LIMITED: "has_steering_limited_rotation",
}
STALE = {
    "static_pcd_drift_detected", "control_pose_stale", "scene_or_admission_stale",
    "feedback_timeout", "waiting_for_pose_convergence",
}
BLOCKS = (
    "forward_corridor_blocked", "final_approach_no_safe_direct_command",
    "stagnation_blocked_waiting_clearance", "no_escape_route_operator",
    "replan_timeout", "confirming_corridor_clearance",
    "corrected_command_collision_unknown_or_outside_scene",
    "no_safe_command_above_native_translation_threshold",
    "rotation swept volume occupied", "blocked_pivot_forward_detour_required",
)
HOLDS = {"SAFETY_HOLD", "REVERSING", "REAR_LOOK_SCAN"}
ROTATIONS = {"ROTATING", "ALIGN"}
MOVES = {"MOVING", "FINAL_APPROACH"}
KNOWN = HOLDS | ROTATIONS | MOVES | {"WAITING_FOR_FEEDBACK", "WAITING_FOR_REPLAN"} | {
    "VERIFYING_ARRIVAL", "ARRIVED",
}
NOTES = [
    "按当前行到下一行计时，优先使用单调时钟。每步最多计 0.5 秒，超出部分单列为 telemetry_gap_s。活动时间剔除末尾连续 ARRIVED。",
    "轨迹 ID 变化与指令角速度反号仅为路径或侧向切换代理。确认切换需要候选路径遥测，指令 CSV 无法证明旧路径可行性。",
    "无法从指令推断实测轮角 q_meas[4] 或底盘实测位移。",
    "steering_throttle_cmd_loss_s 是指令侧损失时间上界代理，不代表实测位移或可节省时间。转向类包含正常旋转。",
    "事件按活动行统计，状态事件可包含暂停行。零活动时长的运行不参与单次占比统计。",
]


def number(value, default=None):
    try:
        result = float(value)
        return result if math.isfinite(result) else default
    except (ValueError, TypeError):
        return default


def wall(value):
    seconds = number(value)
    if seconds is not None:
        return seconds
    try:
        return datetime.fromisoformat(value.replace("Z", "+00:00")).timestamp()
    except (ValueError, AttributeError):
        return None


def interval(first, second):
    for key, parse in (("monotonic_s", number), ("wall_time", wall)):
        a, b = parse(first.get(key)), parse(second.get(key))
        if a is not None and b is not None:
            return max(0.0, b - a)
    return 0.0


def flag(value):
    return {"true": True, "1": True, "false": False, "0": False}.get(
        str(value).strip().lower()
    )


def classify(row):
    state = row["state"]
    reason = row.get("reason", "").strip()
    if (state not in KNOWN or flag(row.get("enabled")) is not True
            or flag(row.get("paused")) is not False
            or flag(row.get("manual_override")) is not False):
        return UNKNOWN
    if state == "VERIFYING_ARRIVAL" and not reason:
        return NORMAL
    if state == "WAITING_FOR_REPLAN":
        physical = row.get("physical_reason", "").strip()
        if not reason.startswith(BLOCKS) and not physical.startswith(BLOCKS) and reason not in STALE:
            return UNKNOWN
    if (state == "WAITING_FOR_FEEDBACK" or reason in STALE
            or flag(row.get("latest_packet_valid")) is False):
        return FEEDBACK
    if state in HOLDS or state == "WAITING_FOR_REPLAN":
        return SAFETY
    scale = number(row.get("steering_scale"), 1.0)
    source = "steering_scale" in row.get("speed_limit_sources", "")
    if state in ROTATIONS:
        if scale < .99 or reason == "braking before alignment":
            return LIMITED
        return NOMINAL
    if state in MOVES and source and scale < .95 and number(row.get("v_before_scale"), 0) > .02:
        return TRANSLATION
    return NORMAL


def yaw_flips(samples):
    """Compare consecutive sustained bouts from previous end to next onset."""
    previous = sign = count = 0
    sustained_end = 0.0
    end = start = duration = 0.0
    for time, dt, rate in samples:
        direction = 1 if rate >= .08 else -1 if rate <= -.08 else 0
        if direction != sign or time > end + 1e-8:
            sign, start, duration = direction, time, 0.0
        if sign:
            duration += dt
            if duration >= .2 - 1e-8:
                if previous == -sign and start - sustained_end <= 3 + 1e-8:
                    count += 1
                previous, sustained_end = sign, time + dt
        end = time + dt
    return count


def analyze_run(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    stop = len(rows)
    while stop and rows[stop - 1]["state"] == "ARRIVED":
        stop -= 1
    seconds = dict.fromkeys(BUCKETS, 0.0)
    details = dict.fromkeys(DETAILS, 0.0)
    flags = dict.fromkeys(EVENTS.values(), False)
    segments, samples = [], []
    current = {}
    last_id = None
    switches = 0
    total = gap = loss = elapsed = 0.0
    for i, row in enumerate(rows):
        raw = interval(row, rows[i + 1]) if i + 1 < len(rows) else 0.0
        dt = min(.5, raw)
        total += dt
        if i >= stop:
            continue
        gap += raw - dt
        state = row["state"]
        kind = classify(row)
        if kind in DETAILS:
            details[kind] += dt
        else:
            seconds[kind] += dt
        if kind == TRANSLATION:
            speed = number(row.get("cmd_linear_x"))
            if speed is not None:
                loss += dt * max(0, 1 - abs(speed) / float(row["v_before_scale"]))
        tid = row.get("trajectory_id", "").strip()
        if tid:
            if last_id and tid != last_id:
                switches += 1
            last_id = tid
        samples.append((elapsed, dt, number(row.get("cmd_angular_z"), 0)))
        for event, key in EVENTS.items():
            if event != (kind if event == LIMITED else state):
                current.pop(event, None)
                continue
            flags[key] = True
            if event not in current:
                segment = dict(event=event, start_rel_s=elapsed, duration_s=0.0,
                               prev_state=rows[i-1]["state"] if i else None, reasons=Counter())
                current[event] = segment
                segments.append(segment)
            segment = current[event]
            segment["duration_s"] += dt
            reason = row.get("reason") or row.get("physical_reason")
            if reason:
                segment["reasons"][reason] += dt
        elapsed += raw
        if raw > .5:
            current.clear()
    for segment in segments:
        reasons = segment.pop("reasons")
        segment["top_reason"] = reasons.most_common(1)[0][0] if reasons else ""
    seconds[WHEEL] = sum(details.values())
    active = sum(seconds.values())
    return dict(file=path.name, terminal_state=rows[-1]["state"] if rows else "EMPTY",
                total_s=total, active_s=active, telemetry_gap_s=gap, bucket_s=seconds,
                bucket_shares={k: v / active if active else None for k, v in seconds.items()},
                steering_throttle_cmd_loss_s=loss, trajectory_id_switches=switches,
                yaw_rate_sign_flips=yaw_flips(samples), segments=segments, **flags,
                **{k + "_s": v for k, v in details.items()})


def aggregate(runs):
    active = sum(r["active_s"] for r in runs)
    buckets = {}
    for key in BUCKETS:
        shares = [r["bucket_shares"][key] for r in runs if r["active_s"]]
        seconds = sum(r["bucket_s"][key] for r in runs)
        buckets[key] = dict(seconds=seconds, pooled_share=seconds / active if active else None,
                            median_share=statistics.median(shares) if shares else None,
                            mean_share=statistics.mean(shares) if shares else None)
    focus = [dict(file=r["file"], terminal_state=r["terminal_state"],
                  reversing_s=sum(s["duration_s"] for s in r["segments"] if s["event"] == "REVERSING"),
                  steering_limited_rotation_s=r["steering_limited_rotation_s"],
                  trajectory_id_switches=r["trajectory_id_switches"], yaw_rate_sign_flips=r["yaw_rate_sign_flips"])
             for r in runs if r["has_reversing"] or r["has_steering_limited_rotation"]]
    return dict(count=len(runs), active_s=active, buckets=buckets, focus=focus,
                terminal_counts=Counter(r["terminal_state"] for r in runs),
                event_counts={k: sum(r[k] for r in runs) for k in EVENTS.values()},
                totals={k: sum(r[k] for r in runs) for k in [
                    "total_s", "telemetry_gap_s", "steering_throttle_cmd_loss_s",
                    *(d + "_s" for d in DETAILS)]})


def markdown(report):
    lines = ["# 实车指令时间归因", ""] + ["- " + note for note in NOTES]
    for key, title in [("all", "全部运行"), ("arrived", "仅 ARRIVED")]:
        group = report[key]
        lines += ["", f"## {title}（{group['count']} 次，活动 {group['active_s']:.2f} 秒）", ""]
        for label, name in [("终态", "terminal_counts"), ("事件次数（按运行）", "event_counts"),
                            ("时间（秒）", "totals")]:
            lines += [label + "　" + "，".join(f"{k} {v:.2f}" if name == "totals" else f"{k} {v}"
                                           for k, v in group[name].items()), ""]
        lines += ["|归因|秒|合并占比|单次中位数|单次均值|", "|---|---:|---:|---:|---:|"]
        for bucket, stats in group["buckets"].items():
            values = [stats[k] for k in ("pooled_share", "median_share", "mean_share")]
            lines.append(f"|{bucket}|{stats['seconds']:.2f}|" +
                         "|".join("—" if v is None else f"{v:.2%}" for v in values) + "|")
        if group["focus"]:
            lines += ["", "### 重点运行", "", "|文件|终态|倒车秒|受限旋转秒|轨迹变化|角速度反号|",
                      "|---|---|---:|---:|---:|---:|"]
            for r in group["focus"]:
                lines.append(f"|{r['file']}|{r['terminal_state']}|{r['reversing_s']:.2f}|"
                             f"{r['steering_limited_rotation_s']:.2f}|{r['trajectory_id_switches']}|"
                             f"{r['yaw_rate_sign_flips']}|")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-dir", type=Path, default=Path("/home/demo/lyy/n01_runtime/run_cmd"))
    parser.add_argument("--glob", action="append")
    parser.add_argument("--json-out", type=Path)
    parser.add_argument("--md-out", type=Path)
    args = parser.parse_args()
    paths = sorted({p for pattern in args.glob or DEFAULT_GLOBS
                    for p in args.input_dir.glob(pattern) if p.is_file()})
    if not paths:
        parser.error("No matching CSV files")
    runs = [analyze_run(p) for p in paths]
    report = dict(notes=NOTES, runs=runs, all=aggregate(runs),
                  arrived=aggregate([r for r in runs if r["terminal_state"] == "ARRIVED"]))
    summary = markdown(report)
    if args.json_out:
        args.json_out.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                                 encoding="utf-8")
    if args.md_out:
        args.md_out.write_text(summary, encoding="utf-8")
    print(summary, end="")


if __name__ == "__main__":
    main()
