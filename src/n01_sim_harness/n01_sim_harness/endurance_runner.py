"""Run continuous Route A round trips against one isolated ROS stack."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import signal
from tempfile import TemporaryDirectory
import time

import rclpy
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

from .map_world import MapWorld
from .process_set import ProcessSet
from .sim_case_metrics import _astar_stats, _planner_metrics
from .sim_observer import Observer
from .sim_reports import _table, write_traces
from .sim_runner import _observe_goal
from .sim_stack import (
    DEFAULT_MAP, DOMAIN, FOOTPRINT, REPORT_ROOT, RMW, _spin_until,
    controller_command, stack_command, submit_goal, wait_for_stack, world_command,
)

SOUTH = (2.2, 7.725, math.pi / 2)
NORTH = (2.2, 14.5, -math.pi / 2)
LEG_TIMEOUT_S = 70.0


def positive_int(value):
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("must be at least 1")
    return number


def positive_minutes(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be finite and greater than zero")
    return number


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cycles", type=positive_int, default=10, help="Number of round trips")
    parser.add_argument("--max-minutes", type=positive_minutes, default=30.0,
                        help="Wall-clock run limit including startup")
    parser.add_argument("--report-dir", type=Path, help="Directory for reports and process logs")
    return parser.parse_args(argv)


def cycle_missions(cycle):
    """Build northbound and southbound legs, alternating obstacle type on odd cycles."""
    obstacle_kind = None if cycle % 2 == 0 else "pedestrian" if cycle % 4 == 1 else "agv"
    for direction, start, destination in (("north", SOUTH, NORTH), ("south", NORTH, SOUTH)):
        northbound = direction == "north"
        sign = 1 if northbound else -1
        obstacles = []
        if obstacle_kind:
            pedestrian = obstacle_kind == "pedestrian"
            obstacles.append({
                "kind": obstacle_kind, "name": f"oncoming_{obstacle_kind}",
                "x": 2.2 if pedestrian else 2.35,
                "y": 13.8 if northbound else 8.425,
                "yaw": -sign * math.pi / 2, "vy": -sign * (0.55 if pedestrian else 0.45),
                "trigger_robot_y_min" if northbound else "trigger_robot_y_max":
                    8.8 if northbound else 13.425,
                "max_travel_s": 10.0 if pedestrian else 13.0,
            })
        yield {
            "id": f"cycle-{cycle:02d}-{direction}", "direction": direction,
            "start": list(start), "goal": [*destination[:2], sign * math.pi / 2],
            "expect": {"result": "ARRIVED"}, "dynamic_obstacles": obstacles,
        }


def process_snapshot(processes, proc_root=Path("/proc")):
    """Read RSS in MiB for the launch roots and their process groups."""
    groups = {process.pid: name for name, process, _ in processes.items}
    members = {name: [] for name in groups.values()}
    for entry in proc_root.iterdir():
        if not entry.name.isdecimal():
            continue
        try:
            stat = (entry / "stat").read_text(encoding="utf-8")
            # The comm field is parenthesized and may contain spaces or parentheses.
            fields = stat[stat.rindex(")") + 2:].split()
            name = groups.get(int(fields[2]))
            if name is None or fields[0] in ("Z", "X"):
                continue
            status = (entry / "status").read_text(encoding="utf-8")
        except (OSError, ValueError, IndexError):
            continue
        rss = next((int(line.split()[1]) / 1024 for line in status.splitlines()
                    if line.startswith("VmRSS:")), None)
        command = stat[stat.index("(") + 1:stat.rindex(")")]
        members[name].append({"pid": int(entry.name), "command": command, "rss_mb": rss})
    return {
        name: {"alive": process.poll() is None,
               "rss_mb": round(sum(member["rss_mb"] or 0 for member in members[name]), 3),
               "members": sorted(members[name], key=lambda member: member["pid"])}
        for name, process, _ in processes.items
    }


class EnduranceProcesses(ProcessSet):
    def __init__(self, env, log_dir, check_interrupted):
        super().__init__(env, log_dir)
        self.check_interrupted = check_interrupted
        self.health = {}
        self.expected_pids = set()
        self.missing_pids = []
        self.peak_rss = {}
        self.next_sample = 0.0

    def sample(self):
        self.health = process_snapshot(self)
        current = {member["pid"] for group in self.health.values() for member in group["members"]}
        self.missing_pids = sorted(self.expected_pids - current)
        for name, group in self.health.items():
            self.peak_rss[name] = max(group["rss_mb"], self.peak_rss.get(name, 0))
        self.next_sample = time.monotonic() + 1.0
        return current

    def assert_alive(self):
        self.check_interrupted()
        super().assert_alive()
        if time.monotonic() >= self.next_sample:
            self.sample()
        if self.missing_pids:
            raise RuntimeError(f"ROS child processes exited: {self.missing_pids}")


def _configure_leg(observer, client, processes, mission, remaining):
    request = SetParametersAtomically.Request()
    payload = json.dumps({"id": mission["id"], "dynamic_obstacles": mission["dynamic_obstacles"]})
    request.parameters = [Parameter("mission_json", value=payload).to_parameter_msg()]
    observer.world = {}
    observer.world_samples.clear()
    observer.status_changes.clear()
    future = client.call_async(request)
    if not _spin_until(observer, future.done, min(3.0, remaining()), processes):
        client.remove_pending_request(future)
        raise RuntimeError("simulator did not acknowledge new mission settings")
    response = future.result()
    if not response.result.successful:
        raise RuntimeError("simulator rejected mission settings: " + response.result.reason)
    if not _spin_until(observer, lambda: observer.world.get("mission_id") == mission["id"],
                       min(3.0, remaining()), processes):
        raise RuntimeError("no simulator samples for the new mission")


def _run_leg(observer, client, processes, mission, remaining, planner_log, log_offset):
    started = time.monotonic()
    result, reason = "HARNESS_ERROR", ""
    try:
        _configure_leg(observer, client, processes, mission, remaining)
        goal_id = submit_goal(observer, processes, mission["goal"], remaining)
        timeout = max(0.0, min(LEG_TIMEOUT_S - (time.monotonic() - started), remaining()))
        result, reason = _observe_goal(dict(mission, timeout_s=timeout), observer, processes,
                                       planner_log, time.monotonic(), goal_id)
        if result == "ARRIVED":
            # Drain queued plant samples before classifying the finished leg.
            _spin_until(observer, lambda: False, min(0.2, remaining()), processes)
            if observer.world.get("collision_count"):
                result, reason = "COLLISION", "footprint contact at the end of the leg"
            elif observer.world.get("out_of_boundary_count"):
                result, reason = "OUT_OF_BOUNDARY", "footprint left the known map at the end of the leg"
    except (OSError, RuntimeError, ValueError) as exc:
        reason = str(exc)
    finally:
        observer.enable_pub.publish(Bool(data=False))

    samples = [sample for sample in observer.world_samples if sample.get("mission_id") == mission["id"]]
    write_traces(planner_log.parent / mission["id"], samples, observer.status_changes)
    world = samples[-1] if samples else {}
    pose = world.get("pose")
    with planner_log.open("rb") as stream:
        stream.seek(log_offset)
        astar, _ = _planner_metrics(stream.read().decode("utf-8", errors="replace"))
        log_offset = stream.tell()
    row = {
        "id": mission["id"], "direction": mission["direction"], "result": result, "reason": reason,
        "duration_s": round(time.monotonic() - started, 3),
        "final_pos_err_m": round(math.dist(pose[:2], mission["goal"][:2]), 4) if pose else None,
        "min_clearance_m": world.get("min_clearance_m"),
        "collision_count": world.get("collision_count"),
        "out_of_boundary_count": world.get("out_of_boundary_count"),
        "dynamic_interaction_confirmed": world.get("dynamic_interaction_confirmed"),
        "dynamic_obstacles": mission["dynamic_obstacles"], "astar_samples_ms": astar,
        **_astar_stats(astar),
    }
    return row, log_offset


def _cycle_result(cycle, legs, processes):
    processes.sample()
    result = next((leg["result"] for leg in legs if leg["result"] != "ARRIVED"),
                  "ARRIVED" if len(legs) == 2 else "TIMEOUT")
    health = processes.health
    alive = all(group["alive"] for group in health.values()) and not processes.missing_pids
    return {
        "cycle": cycle, "result": result, "arrived": result == "ARRIVED",
        "duration_s": round(sum(leg["duration_s"] for leg in legs), 3),
        "final_pos_err_m": legs[-1]["final_pos_err_m"],
        "min_clearance_m": min((leg["min_clearance_m"] for leg in legs
                                if leg["min_clearance_m"] is not None), default=None),
        **{key: (sum(leg[key] for leg in legs) if all(leg[key] is not None for leg in legs)
                 else None) for key in ("collision_count", "out_of_boundary_count")},
        "obstacle_kind": next((obstacle["kind"] for leg in legs for obstacle in leg["dynamic_obstacles"]), None),
        "processes_alive": alive, "missing_process_pids": processes.missing_pids,
        "process_health": health, "peak_rss_mb": dict(processes.peak_rss),
        **_astar_stats([value for leg in legs for value in leg["astar_samples_ms"]]),
        "legs": legs,
    }


def _write_endurance_report(run_dir, report):
    (run_dir / "endurance_report.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    rows = report["cycles"]
    lines = ["# N-01 Route A endurance", "", f"Overall **{report['status']}**", "",
             f"Completed {report['arrived_cycles']}/{report['requested_cycles']} round trips "
             f"in {report['duration_s']:.1f} s on ROS domain {DOMAIN}.",
             "", report["reason"], ""]
    lines += _table(rows, ["cycle", "obstacle_kind", "result", "duration_s", "final_pos_err_m",
                           "min_clearance_m", "collision_count", "out_of_boundary_count",
                           "astar_p95_ms", "processes_alive"])
    health_rows = [
        {"cycle": row["cycle"], "process_group": name, "rss_mb": group["rss_mb"],
         "peak_rss_mb": row["peak_rss_mb"][name], "alive": group["alive"]}
        for row in rows for name, group in row["process_health"].items()
    ]
    lines += ["", "## Process health", ""]
    lines += _table(health_rows, ["cycle", "process_group", "rss_mb", "peak_rss_mb", "alive"])
    (run_dir / "endurance_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def configure_direct_discovery(env, directory):
    """Keep the live launch's graph guard from spawning a detached ROS daemon."""
    ros2 = shutil.which("ros2", path=env.get("PATH"))
    if ros2 is None:
        raise RuntimeError("ros2 is missing from PATH")
    wrapper = Path(directory) / "ros2"
    wrapper.write_text(
        "#!/bin/sh\n"
        'if [ "$#" -eq 2 ] && [ "$1" = node ] && [ "$2" = list ]; then\n'
        '    set -- "$@" --no-daemon\n'
        "fi\n"
        f'exec {shlex.quote(str(Path(ros2).resolve()))} "$@"\n',
        encoding="utf-8",
    )
    wrapper.chmod(0o700)
    env["PATH"] = str(wrapper.parent) + os.pathsep + env.get("PATH", os.defpath)


def run_endurance(args, run_dir):
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN, RMW_IMPLEMENTATION=RMW,
               ROS_LOG_DIR=str(run_dir / "ros_logs"), N01_RUNTIME_DIR=str(run_dir))
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, RMW_IMPLEMENTATION=RMW)
    planner_log = run_dir / "real_stack.log"
    observer = None
    cycles = []
    reason = ""
    started = time.monotonic()
    deadline = started + args.max_minutes * 60

    def remaining():
        return max(0.0, deadline - time.monotonic())

    stop_requested = False

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    def check_interrupted():
        if stop_requested:
            raise KeyboardInterrupt

    processes = EnduranceProcesses(env, run_dir, check_interrupted)
    previous_handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    cli_directory = None
    try:
        world = MapWorld(DEFAULT_MAP.pgm, DEFAULT_MAP.meta, FOOTPRINT)
        for pose in (SOUTH, NORTH, (SOUTH[0], SOUTH[1], NORTH[2]), (NORTH[0], NORTH[1], SOUTH[2])):
            if not world.verify_pose(pose, 0.85)["safe"]:
                raise ValueError(f"invalid Route A endpoint {pose}")
        cli_directory = TemporaryDirectory(prefix="n01-endurance-")
        configure_direct_discovery(env, cli_directory.name)
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        for name, command in (
            ("real_stack", stack_command(DEFAULT_MAP)),
            ("sim_world", world_command({"start": SOUTH}, DEFAULT_MAP)),
            ("controller", controller_command("route-a-endurance", follow_updates=True)),
        ):
            check_interrupted()
            processes.start(name, command)
        observer = Observer()
        client = observer.create_client(SetParametersAtomically,
                                        "/n01_sim_world/set_parameters_atomically")
        if not wait_for_stack(observer, processes, 90.0, remaining):
            raise RuntimeError("navigation readiness deadline expired")
        if not _spin_until(observer, client.service_is_ready, min(5.0, remaining()), processes):
            raise RuntimeError("simulator mission configuration service unavailable")
        processes.expected_pids = processes.sample()
        log_offset = 0
        for cycle in range(1, args.cycles + 1):
            legs = []
            for mission in cycle_missions(cycle):
                check_interrupted()
                if remaining() <= 0:
                    break
                leg, log_offset = _run_leg(observer, client, processes, mission,
                                           remaining, planner_log, log_offset)
                legs.append(leg)
                if leg["result"] != "ARRIVED":
                    break
            if legs:
                row = _cycle_result(cycle, legs, processes)
                cycles.append(row)
                print(f"[n01_sim_endurance] cycle {cycle}: {row['result']}", flush=True)
                if not row["processes_alive"]:
                    reason = "A ROS process exited during endurance."
                    break
                if not row["arrived"]:
                    reason = legs[-1]["reason"]
                    break
            if remaining() <= 0:
                break
        check_interrupted()
        if len(cycles) < args.cycles and remaining() <= 0:
            reason = "Wall-clock endurance limit reached."
    except KeyboardInterrupt:
        reason = "Endurance run interrupted."
    except (OSError, RuntimeError, ValueError) as exc:
        reason = str(exc)
    finally:
        try:
            try:
                if observer is not None:
                    observer.destroy_node()
            finally:
                try:
                    processes.close()
                finally:
                    if rclpy.ok():
                        rclpy.shutdown()
            leftovers = processes.live_groups()
            arrived = sum(row["arrived"] for row in cycles)
            passed = arrived == args.cycles and not leftovers and not reason
            report = {
                "schema": "n01.endurance_report.v1", "status": "PASS" if passed else "FAIL",
                "reason": reason or ("Child process groups remained after shutdown." if leftovers else ""),
                "ros_domain_id": int(DOMAIN), "requested_cycles": args.cycles, "arrived_cycles": arrived,
                "max_minutes": args.max_minutes, "duration_s": round(time.monotonic() - started, 3),
                "map_pgm": str(DEFAULT_MAP.pgm), "map_meta": str(DEFAULT_MAP.meta),
                "leftover_process_groups": leftovers, "cycles": cycles,
            }
            _write_endurance_report(run_dir, report)
        finally:
            try:
                if cli_directory is not None:
                    cli_directory.cleanup()
            finally:
                for sig, handler in previous_handlers.items():
                    signal.signal(sig, handler)
    return report


def main(argv=None):
    args = parse_args(argv)
    run_dir = (args.report_dir or REPORT_ROOT / time.strftime("endurance_%Y%m%d_%H%M%S")).resolve()
    run_dir.mkdir(parents=True, exist_ok=False)
    report = run_endurance(args, run_dir)
    print(run_dir / "endurance_report.json")
    return 0 if report["status"] == "PASS" else 1
