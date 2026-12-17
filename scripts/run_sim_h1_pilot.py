#!/usr/bin/env python3
"""Run a counterbalanced H1 pilot after sourcing install/setup.bash."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
SCENARIO = ROOT / "src/n01_sim_harness/scenarios/stage3_custom_map_smoke.json"
OUTPUT = Path.home() / "lyy/n01_runtime/research/sim_h1_pilot"
REPORT = ROOT / "docs/research/sim_h1_pilot_verification"


def capture(run_case, case, files, directory, pair, condition):
    # CUSTOM-02 heads east then turns north around the inside wall.
    angle = .45 if condition == "same_side" else -.45
    preset = [angle, angle, -angle, -angle]
    tag = f"{pair}_{condition}"
    logs = directory / tag
    logs.mkdir()
    command = [sys.executable, str(ROOT / "scripts/record_research_telemetry.py"),
               "--out-dir", str(logs), "--experiment-id", "sim_h1_pilot",
               "--pair-id", pair, "--condition", condition, "--run-tag", tag,
               "--initial-wheel-deg", str(math.degrees(angle)), "--map-path", str(files.pcd),
               "--notes", f"CUSTOM-02 tau=0.35 initial_steering={preset}"]
    recorder = subprocess.Popen(command, start_new_session=True)
    try:
        case = dict(case, initial_steering=preset, steering_tau_s=.35)
        result = run_case(case, os.environ.copy(), logs, files)
    finally:
        recorder.send_signal(signal.SIGINT)
        try:
            recorder.wait(timeout=10)
        except subprocess.TimeoutExpired:
            recorder.kill()
            recorder.wait()
            raise
    (logs / "result.json").write_text(json.dumps(result, indent=2))
    if recorder.returncode or not result["passed"] or result["result"] != "ARRIVED":
        raise RuntimeError(f"{tag}: recorder={recorder.returncode}, see {logs}/result.json")
    path, = logs.glob("sim_h1_pilot_*.jsonl")
    with path.open() as stream:
        frames = sum(json.loads(line)["record_type"] == "frame" for line in stream)
    with (logs / case["id"] / "world_state.jsonl").open() as stream:
        poses = [json.loads(line)["pose"] for line in stream]
    turn = next((p for p in poses if p[1] >= case["start"][1] + .5), None)
    if not frames or turn is None or math.sin(turn[2]) <= 0:
        raise RuntimeError(f"{tag}: frames={frames}, left turn unconfirmed: {turn}")
    print(tag, frames, turn, flush=True)
    return path


def main():
    os.environ.update(ROS_DOMAIN_ID="216", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                      N01_RESEARCH_TELEMETRY="1")
    import rclpy
    from n01_sim_harness.sim_runner import run_case
    from n01_sim_harness.sim_stack import resolve_scenario_map, scenario_cases

    directory = OUTPUT / str(time.time_ns())
    directory.mkdir(parents=True)
    scenario = json.loads(SCENARIO.read_text())
    case = next(c for c in scenario_cases(scenario) if c["id"] == "CUSTOM-02")
    files = resolve_scenario_map(scenario, SCENARIO, directory)
    inputs = []
    conditions = ("same_side", "opposite_side")
    rclpy.init(args=[])
    try:
        for pair, order in (("p01", conditions), ("p02", conditions[::-1])):
            for condition in order:
                path = capture(run_case, case, files, directory, pair, condition)
                inputs.extend(["--input", str(path)])
    finally:
        rclpy.shutdown()
    report = REPORT.with_suffix(".json")
    subprocess.run([sys.executable, str(ROOT / "scripts/calibrate_h1_4ws_steering.py"),
                    *inputs, "--json-out", str(report), "--md-out", str(REPORT.with_suffix(".md"))],
                   check=True)
    h1 = json.loads(report.read_text())["h1"]
    print(h1)
    if h1["n"] != 2:
        raise RuntimeError("Expected two complete ARRIVED pairs")


if __name__ == "__main__":
    main()
