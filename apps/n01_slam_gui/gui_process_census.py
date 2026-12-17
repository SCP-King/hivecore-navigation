# -*- coding: utf-8 -*-
"""Read-only process census, safe PID-identity signaling, and PointCloud2 decoding."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import threading
import time
from pathlib import Path
from typing import Callable

import numpy as np

from gui_config import NODE_EXEC_HINTS, UNMANAGED_HINTS, _PROC_DENY


def _abs_name(name: str, ns: str) -> str:
    ns = (ns or "/").rstrip("/")
    return f"{ns}/{name}" if ns else f"/{name}"


def _proc_start_ticks(pid: int) -> int | None:
    """Linux /proc starttime（字段 22），用于防止 PID 复用误发信号。"""
    try:
        with open(f"/proc/{pid}/stat", "rb") as fh:
            raw = fh.read().decode("ascii", "replace")
        fields = raw.rsplit(") ", 1)[1].split()
        return int(fields[19])
    except (OSError, IndexError, ValueError):
        return None


def _safe_signal_record(record: dict, sig: int) -> bool:
    """只向快照中同一 PID、同一启动时刻的进程发信号。"""
    pid = int(record["pid"])
    expected = record.get("start_ticks")
    if expected is None or _proc_start_ticks(pid) != expected:
        return False
    try:
        os.kill(pid, sig)
        return True
    except ProcessLookupError:
        return False


def _ps_snapshot() -> list[dict]:
    """一次 ps 快照，兼供节点归属普查与轻量性能日志。失败返回空列表。"""
    try:
        out = subprocess.run(
            ["ps", "-eo",
             "pid=,ppid=,pgid=,etime=,pcpu=,pmem=,rss=,comm=,cmd="],
            capture_output=True, text=True, timeout=5,
        )
    except Exception:  # noqa: BLE001
        return []
    rows = []
    for line in out.stdout.splitlines():
        parts = line.strip().split(None, 8)
        if len(parts) < 9:
            continue
        try:
            pid, ppid, pgid = int(parts[0]), int(parts[1]), int(parts[2])
            pcpu, pmem, rss_kb = float(parts[4]), float(parts[5]), int(parts[6])
        except ValueError:
            continue
        start_ticks = _proc_start_ticks(pid)
        rows.append({
            "pid": pid, "ppid": ppid, "pgid": pgid,
            "etime": parts[3], "pcpu": pcpu, "pmem": pmem,
            "rss_kb": rss_kb, "comm": parts[7], "cmd": parts[8],
            "start_ticks": start_ticks,
        })
    return rows


class RuntimePerfLogger:
    """Rate-limited JSONL process telemetry, normally fed by the ROS census ps."""

    PROCESS_NAMES = (
        "mapping_lite", "localization_lite", "scan_planner",
        "navigation_controller", "slam_lite_gui", "live_scan_bridge",
        "static_map", "dynamic_obstacle_tracker", "fastlio_mapping",
        "n01_fast_lio_loc", "ros2_bag", "ros2 bag", "rosbag2",
    )

    def __init__(self, logs_dir: str | Path, interval_s: float = 5.0) -> None:
        self.logs_dir = Path(logs_dir)
        self.interval_s = float(interval_s)
        self.last_sample_mono = float("-inf")
        self.path: Path | None = None
        self._stream = None
        self._lock = threading.Lock()

    @classmethod
    def _selected(cls, rows: list[dict]) -> list[dict]:
        selected = []
        for row in rows:
            comm = str(row.get("comm", ""))
            identity = f"{comm} {row.get('cmd', '')}".lower()
            if not any(name in identity for name in cls.PROCESS_NAMES):
                continue
            try:
                selected.append({
                    "pid": int(row["pid"]),
                    "comm": comm or Path(str(row.get("cmd", ""))).name,
                    "pcpu": float(row.get("pcpu", 0.0)),
                    "pmem": float(row.get("pmem", 0.0)),
                    "rss_mb": round(float(row.get("rss_kb", 0.0)) / 1024.0, 3),
                })
            except (KeyError, TypeError, ValueError):
                continue
        return selected

    def sample(self, *, desk_mode: str = "", nav_active: bool = False,
               snapshot: list[dict] | None = None, force: bool = False,
               now_mono: float | None = None, now_wall: float | None = None) -> bool:
        """Write one snapshot; ``force`` is intended for explicit diagnostics/tests."""
        if not force and not (desk_mode or nav_active):
            return False
        mono = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            if mono - self.last_sample_mono < self.interval_s:
                return False
            self.last_sample_mono = mono
        rows = _ps_snapshot() if snapshot is None else snapshot
        wall = time.time() if now_wall is None else float(now_wall)
        record = {
            "ts": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(wall)),
            "mono_s": round(mono, 3),
            "desk_mode": str(desk_mode),
            "nav_active": bool(nav_active),
            "procs": self._selected(rows),
        }
        try:
            with self._lock:
                if self._stream is None:
                    self.logs_dir.mkdir(parents=True, exist_ok=True)
                    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(wall))
                    self.path = self.logs_dir / f"perf_{stamp}.jsonl"
                    self._stream = self.path.open("a", encoding="utf-8", buffering=1)
                self._stream.write(json.dumps(record, ensure_ascii=False,
                                              separators=(",", ":")) + "\n")
                self._stream.flush()
            return True
        except OSError:
            return False

    def close(self) -> None:
        with self._lock:
            stream, self._stream = self._stream, None
        if stream is not None:
            try:
                stream.close()
            except OSError:
                pass


def _is_protected(cmd: str) -> bool:
    return any(tok in cmd for tok in _PROC_DENY)


def _pid_alive(pid: int) -> bool:
    """进程是否还活着。僵尸（Z）算已死——它只剩一个 pid，不再执行任何代码。"""
    try:
        with open(f"/proc/{pid}/stat", "rb") as f:
            raw = f.read().decode("ascii", "replace")
        rest = raw.rsplit(") ", 1)[1].split()
        if rest and rest[0] == "Z":
            return False
        return True
    except FileNotFoundError:
        return False
    except (OSError, IndexError):
        pass
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _fmt_proc(p: dict) -> str:
    """宿主进程 → “pid 123（pgid 123，up 01:02）”。"""
    extra = []
    if p.get("pgid"):
        extra.append(f"pgid {p['pgid']}")
    if p.get("etime"):
        extra.append(f"up {p['etime']}")
    return "pid " + str(p["pid"]) + ("（" + "，".join(extra) + "）" if extra else "")


def _node_hints(node_name: str) -> tuple[str, tuple | None]:
    """节点绝对名 → (匹配用短名, 白名单 hints)。命名空间节点按最后一段匹配。"""
    base = node_name.lstrip("/")
    short = base.rsplit("/", 1)[-1]
    return short, (NODE_EXEC_HINTS.get(base) or NODE_EXEC_HINTS.get(short))


def host_procs(node_name: str, snap: list[dict] | None = None) -> tuple[list[dict], bool]:
    """节点 → (宿主进程, 是否命中可停止白名单)。只读，仅供展示。"""
    short, hints = _node_hints(node_name)
    known = hints is not None
    if not known:
        if len(short) < 5:
            return [], False
        hints = (short,)
    snap = _ps_snapshot() if snap is None else snap
    me = os.getpid()
    return ([r for r in snap if r["pid"] != me and any(h in r["cmd"] for h in hints)], known)


def collect_unmanaged_residue(snap: list[dict] | None = None) -> list[dict]:
    """只读列出疑似未托管残留；PPID=1 不是所有权证明，禁止自动清理。"""
    snap = _ps_snapshot() if snap is None else snap
    me = os.getpid()
    try:
        my_pgid = os.getpgid(0)
    except ProcessLookupError:
        my_pgid = -1
    out = []
    for r in snap:
        if r["pid"] == me or r.get("ppid") != 1:
            continue
        if r.get("pgid") == my_pgid or _is_protected(r["cmd"]):
            continue
        if any(h in r["cmd"] for h in UNMANAGED_HINTS):
            out.append(r)
    return out


def compute_node_kill_plan(node_name: str, snap: list[dict] | None = None,
                           manager=None) -> dict:
    """节点 → {宿主进程, 可停止进程, 受保护进程, 相关 launch 父进程}。纯计算，不发信号。"""
    short, hints = _node_hints(node_name)
    known = hints is not None
    if not hints:
        if len(short) < 6:
            return {"node": node_name, "supported": False, "procs": [],
                    "killable": [], "protected": [], "launch": []}
        hints = (short,)
    snap = _ps_snapshot() if snap is None else snap
    by_pid = {r["pid"]: r for r in snap}
    me = os.getpid()
    procs = [r for r in snap if r["pid"] != me and any(h in r["cmd"] for h in hints)]
    protected = [r for r in procs if _is_protected(r["cmd"])]
    managed_pgids = set()
    if manager is not None:
        with manager.lock:
            managed_pgids = {int(item.get("pgid") or item["proc"].pid)
                             for item in manager.procs.values()}
    candidates = [r for r in procs if not _is_protected(r["cmd"])]
    killable = [r for r in candidates if r.get("pgid") in managed_pgids]
    unmanaged = [r for r in candidates if r.get("pgid") not in managed_pgids]

    def launch_parents(rows: list[dict]) -> list[dict]:
        out: list[dict] = []
        seen: set[int] = set()
        for r in rows:
            cur, depth = r, 0
            while depth < 8:
                par = by_pid.get(cur["ppid"])
                if par is None or par["pid"] == me or par.get("pgid") != r.get("pgid"):
                    break
                if ".launch.py" in par["cmd"]:
                    if par["pid"] not in seen:
                        seen.add(par["pid"])
                        out.append(par)
                    break
                cur = par
                depth += 1
        return out

    return {
        "node": node_name, "supported": True, "procs": procs,
        "killable": killable, "unmanaged": unmanaged, "known": known,
        "protected": protected, "launch": launch_parents(killable),
        "external_launch": launch_parents(unmanaged),
    }


def run_node_kill(node_name: str, plan: dict, include_external: bool = False,
                  log_fn: Callable[[str, str], None] | None = None) -> None:
    """SIGINT 相关 launch 父进程 + 叶子进程，3s 后对残余 SIGKILL。"""
    def _log(sev: str, text: str) -> None:
        if log_fn is not None:
            log_fn(sev, text)

    if not plan["supported"]:
        _log("warn", f"{node_name}: 名称太短或无法匹配，拒绝停止")
        return
    if plan["protected"]:
        _log("warn", f"{node_name}: 命中保护名单（底盘/雷达/手柄等），跳过 pid="
                     f"{[r['pid'] for r in plan['protected']]}")
    pids = {r["pid"] for r in plan["launch"]} | {r["pid"] for r in plan["killable"]}
    external_launch = plan.get("external_launch", []) if include_external else []
    if include_external:
        pids |= {r["pid"] for r in plan["unmanaged"]}
        pids |= {r["pid"] for r in external_launch}
    pids.discard(os.getpid())
    if not pids:
        _log("warn", f"{node_name}: 没有找到可停止的宿主进程（已退出 / 无权限）")
        return
    _log("info", f"停止 {node_name}: SIGINT -> {sorted(pids)}"
                 f"（含 launch {[r['pid'] for r in plan['launch']]}）")
    records = {r["pid"]: r for r in plan["launch"] + plan["killable"]
               + plan["unmanaged"] + external_launch}
    for pid in sorted(pids):
        record = records.get(pid)
        if record is not None:
            _safe_signal_record(record, signal.SIGINT)
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if not any(_pid_alive(p) for p in pids):
            break
        time.sleep(0.2)
    left = [p for p in sorted(pids) if _pid_alive(p)]
    for pid in left:
        record = records.get(pid)
        if record is not None:
            _safe_signal_record(record, signal.SIGKILL)
    if left:
        _log("warn", f"{node_name}: SIGINT 未生效，已 SIGKILL {left}")
    else:
        _log("ok", f"{node_name}: 已停止")


def pc2_to_xyz(msg, log_fn: Callable[[str, str], None] | None = None) -> np.ndarray | None:
    """按字段偏移把 PointCloud2 解析为 (N,3) float32。失败返回 None。"""
    if msg is None or not msg.data or msg.point_step <= 0:
        return None
    try:
        by_name = {f.name: f for f in msg.fields}
        if not all(n in by_name for n in ("x", "y", "z")):
            return None
        offs = [by_name[n].offset for n in ("x", "y", "z")]
        step = msg.point_step
        n = len(msg.data) // step
        if n == 0:
            return None
        if not msg.is_bigendian:
            dtype = np.dtype(dict(names=['x', 'y', 'z'], formats=['<f4'] * 3,
                                  offsets=offs, itemsize=step))
            records = np.frombuffer(memoryview(msg.data), dtype=dtype, count=n)
            return np.column_stack((records['x'], records['y'], records['z']))
        arr = np.frombuffer(msg.data[: n * step], dtype=np.uint8).reshape(n, step)
        xyz = np.empty((n, 3), dtype=np.float32)
        for i, off in enumerate(offs):
            raw = arr[:, off: off + 4].copy()
            xyz[:, i] = raw.view(np.float32)[:, 0]
        if msg.is_bigendian:
            xyz = xyz.astype(">f4").astype(np.float32)
        return xyz
    except Exception as exc:  # noqa: BLE001
        if log_fn is not None:
            log_fn("warn", f"点云解析失败: {exc}")
        return None
