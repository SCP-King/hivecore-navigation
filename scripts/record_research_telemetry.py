#!/usr/bin/env python3
"""Record controller decisions with the latest localization status."""
import argparse
import json
from pathlib import Path
import re
import signal
import subprocess
import sys
import time


def build_session_meta(repo_root, experiment_id, run_tag, condition, pair_id,
                       initial_wheel_deg, map_path, notes):
    def rev_parse(*args):
        try:
            return subprocess.check_output(
                ["git", "rev-parse", *args, "HEAD"], cwd=repo_root,
                stderr=subprocess.DEVNULL, text=True, timeout=5).strip()
        except (OSError, subprocess.SubprocessError, UnicodeError):
            return ""

    return dict(git_sha=rev_parse(), git_branch=rev_parse("--abbrev-ref"),
                record_type="meta", repo_root=str(repo_root), experiment_id=experiment_id,
                run_tag=run_tag, condition=condition, pair_id=pair_id,
                initial_wheel_deg=initial_wheel_deg, map_path=str(map_path), notes=notes,
                schema="n01.research.decision_telemetry.v1")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default="~/lyy/n01_runtime/research")
    parser.add_argument("--experiment-id", default="h1_pilot")
    parser.add_argument("--run-tag", default="run")
    for name in ("condition", "pair-id", "map-path", "notes"):
        parser.add_argument("--" + name, default="")
    parser.add_argument("--initial-wheel-deg", type=float)
    parser.add_argument("--controller-node", default="/n01_navigation_controller")
    parser.add_argument("--auto-enable", action="store_true")
    args = parser.parse_args()

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    root = Path(__file__).resolve().parents[1]
    meta = build_session_meta(root, args.experiment_id, args.run_tag, args.condition,
                              args.pair_id, args.initial_wheel_deg, args.map_path, args.notes)
    meta["start_wall_time"] = time.time()
    directory = Path(args.out_dir).expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    tag = re.sub(r'[^\w.-]', '_', f"{args.experiment_id}_{args.run_tag}")
    path = directory / f"{tag}_{time.time_ns()}.jsonl"
    count = 0
    latest = None
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    def localization(msg):
        nonlocal latest
        latest = msg.data

    def decision(msg):
        nonlocal count
        received = time.time()
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError("expected JSON object")
        except ValueError as exc:
            print(f"Skipping invalid decision: {exc}", file=sys.stderr)
            return
        print(json.dumps(dict(record_type="frame", rx_wall_time=received,
                              localization_status=latest, data=data)), file=stream)
        count += 1

    def toggle(value, *, strict=True):
        subprocess.run(["ros2", "param", "set", args.controller_node,
                        "research_telemetry_enabled", value], check=strict, timeout=15)

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = rclpy.create_node("research_telemetry_recorder")
    try:
        with path.open("x", encoding="utf-8", buffering=1) as stream:
            print(json.dumps(meta), file=stream)
            node.create_subscription(String, "/n01/localization/status", localization,
                                     qos_profile_sensor_data)
            node.create_subscription(String, "/n01/research/decision_telemetry", decision,
                                     qos_profile_sensor_data)
            try:
                if args.auto_enable:
                    toggle("true")
                print(f"输出文件 {path} | 等待 /n01/research/decision_telemetry 数据中"
                      "（请确保用 N01_RESEARCH_TELEMETRY=1 启动 GUI，任务到达后按 Ctrl+C 结束）...",
                      flush=True)
                while not stopped and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.2)
            finally:
                if args.auto_enable:
                    toggle("false", strict=False)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print(f"{count} frames written to {path}")


if __name__ == "__main__":
    main()
