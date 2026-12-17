#!/usr/bin/env python3
"""Stop one N-01 live navigation process group and any narrowly matched orphans.

The live launch is started under setsid, so its PID is also its private process
group/session ID. ROS launch handles normal shutdown. Process-group escalation
and exact executable matching cover a failed launch or legacy orphans.
"""
import argparse
import os
import signal
import sys
import time
from pathlib import Path

MANAGED_EXECUTABLES = {
    # Migration cleanup only; these names are never launched by current code.
    "n01_navigation_path", "n01_shadow_path_follower",
    "n01_robot_footprint",
    "n01_trajectory_display",
    "n01_environment_display",
    "n01_realtime_reference",
    "static_map_node",
    "n01_live_runtime_supervisor",
    "n01_live_safety_supervisor",
    "n01_live_dynamic_obstacle_tracker",
    "n01_hive2_trajectory_monitor",
    "n01_live_goal_gate",
    "n01_navigation_diagnostics",
    "n01_perception_consistency",
    "n01_run_cmd_logger",
    "scan_planner_node",
}
LAUNCH_SCRIPT = "live_scan.launch.py"
RVIZ_CONFIG = "n01_live_navigation.rviz"


def process_cmdline(pid):
    try:
        raw = Path(f"/proc/{pid}/cmdline").read_bytes()
        return [part.decode(errors="replace") for part in raw.split(bytes([0])) if part]
    except (OSError, ProcessLookupError):
        return []


def proc_stat(pid):
    try:
        raw = Path(f"/proc/{pid}/stat").read_text()
        # comm may contain spaces or parentheses; fields after the final ')'
        # start with state, ppid, pgrp, session.
        tail = raw[raw.rfind(")") + 2:].split()
        return {"state": tail[0], "pgrp": int(tail[2]), "session": int(tail[3])}
    except (OSError, ValueError, IndexError):
        return None


def is_managed_process(pid):
    argv = process_cmdline(pid)
    if not argv:
        return False, None
    basenames = {Path(arg).name for arg in argv}
    if "launch" in argv and "n01_live_navigation" in argv and LAUNCH_SCRIPT in argv:
        return True, "n01 live launch parent"
    matched = sorted(MANAGED_EXECUTABLES.intersection(basenames))
    if matched:
        return True, matched[0]
    if "rviz2" in basenames and any(RVIZ_CONFIG in arg for arg in argv):
        return True, "N-01 RViz"
    return False, None


def discover():
    found = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        matched, role = is_managed_process(pid)
        if matched and pid != os.getpid():
            found.append((pid, role, process_cmdline(pid)))
    return sorted(found)


def group_members(pgid):
    members = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        stat = proc_stat(pid)
        if stat and stat["pgrp"] == pgid and stat["state"] != "Z":
            members.append(pid)
    return members


def signal_group(pgid, sig, label):
    members = group_members(pgid)
    if not members:
        return []
    try:
        os.killpg(pgid, sig)
        print(f"{label}: process group {pgid}, PIDs {members}")
    except ProcessLookupError:
        return []
    except PermissionError:
        print(f"ERROR: permission denied signalling process group {pgid}", file=sys.stderr)
        return members
    return members


def wait_group_gone(pgid, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        members = group_members(pgid)
        if not members:
            return []
        time.sleep(0.2)
    return group_members(pgid)


def wait_pids_gone(pids, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        alive = []
        for pid in pids:
            stat = proc_stat(pid)
            if stat and stat["state"] != "Z":
                alive.append(pid)
        if not alive:
            return []
        time.sleep(0.2)
    return [pid for pid in pids if (stat := proc_stat(pid)) and stat["state"] != "Z"]


def stop_group(launch_pid):
    stat = proc_stat(launch_pid)
    if not stat:
        print(f"Recorded launch PID {launch_pid} is already absent.")
        return []
    matched, role = is_managed_process(launch_pid)
    if not matched or role != "n01 live launch parent":
        # The launch exited and the OS reused the PID.  Never signal a reused
        # PID; treat the stale record as already stopped so the caller can
        # clear the PID file and proceed with legacy-orphan cleanup.
        print(f"Recorded PID {launch_pid} is stale/reused (not an N-01 launch); "
              "clearing stale PID record, not signalling it.")
        return []
    pgid = stat["pgrp"]
    # setsid launch contract: the launch PID must own a private process group.
    if pgid != launch_pid:
        print(f"Recorded PID {launch_pid} has PGID={pgid}, not its own group; "
              "clearing stale PID record, not signalling it.")
        return []
    # Let ROS launch forward SIGINT once. Broadcasting here as well can
    # interrupt a child a second time while it is destroying ROS entities.
    try:
        os.kill(launch_pid, signal.SIGINT)
        print(f"SIGINT: launch PID {launch_pid}")
    except ProcessLookupError:
        pass
    except PermissionError:
        remaining = group_members(pgid)
        print(f"ERROR: permission denied signalling launch PID {launch_pid}; "
              f"process group {pgid} is still alive: {remaining}", file=sys.stderr)
        return remaining
    remaining = wait_group_gone(pgid, 8.0)
    if remaining:
        signal_group(pgid, signal.SIGTERM, "SIGTERM")
        remaining = wait_group_gone(pgid, 3.0)
    if remaining:
        signal_group(pgid, signal.SIGKILL, "SIGKILL (isolated N-01 process group only)")
        remaining = wait_group_gone(pgid, 2.0)
    return remaining


def stop_legacy_orphans():
    targets = discover()
    if not targets:
        print("No legacy N-01 navigation orphan processes found.")
        return []
    print("Legacy N-01 processes outside the managed launch group:")
    for pid, role, argv in targets:
        print(f"  PID {pid}: {role}: {' '.join(argv)[:220]}")
    pids = [item[0] for item in targets]
    for sig, label, wait_s in (
        (signal.SIGINT, "SIGINT", 5.0),
        (signal.SIGTERM, "SIGTERM", 2.0),
        (signal.SIGKILL, "SIGKILL (exact N-01 executable match only)", 2.0),
    ):
        current = [item for item in discover() if item[0] in pids]
        for pid, role, _ in current:
            try:
                os.kill(pid, sig)
                print(f"{label}: PID {pid} ({role})")
            except ProcessLookupError:
                pass
            except PermissionError:
                print(f"ERROR: permission denied for PID {pid}", file=sys.stderr)
        pids = wait_pids_gone(pids, wait_s)
        if not pids:
            break
    return pids


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--launch-pid", type=int,
                        help="PID returned by setsid ros2 launch; its PGID must equal PID")
    args = parser.parse_args()

    print("===== N-01 navigation lifecycle cleanup =====")
    print("Protected: independently managed Lite SLAM, localization adapter, Livox, IMU and robot drivers.")
    remaining = []
    if args.launch_pid:
        remaining = stop_group(args.launch_pid)
        if remaining:
            print("ERROR: managed launch process group remains: " +
                  ", ".join(map(str, remaining)), file=sys.stderr)
            return 2

    # Compatibility path for launch parents killed before the process-group
    # lifecycle was installed. The independent adapter is deliberately excluded.
    orphans = stop_legacy_orphans()
    if orphans:
        print("ERROR: N-01 navigation processes remain: " +
              ", ".join(map(str, orphans)), file=sys.stderr)
        return 2

    print("PASS: N-01 navigation process group and legacy orphans are stopped.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(3)
