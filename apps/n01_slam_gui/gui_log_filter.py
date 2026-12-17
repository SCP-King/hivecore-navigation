import threading
import time


_NOISY_WARN_CATEGORIES = {
    "waiting_for_body_pose_and_map_floor": (
        "ground-wait", "地面基准等待机身位姿和地图地面数据"),
    "floor_unavailable_or_stale": (
        "ground-stale", "地面基准暂不可用或数据已过期"),
    "not able to use velocity motion model": (
        "velocity-model", "运动模型暂缺有效速度，等待新的里程计数据"),
    "dropping lidar scan": (
        "lidar-drop", "激光帧因时间同步或队列拥塞被丢弃"),
}


def normalize_gui_log_line(text: str) -> tuple[str, str | None]:
    """Return concise operator text and a stable category for noisy warnings."""
    clean = str(text or "").strip()
    low = clean.lower()
    for needle, (category, summary) in _NOISY_WARN_CATEGORIES.items():
        if needle in low:
            return summary, category
    if "节点普查" in clean:
        return clean, "node-census"
    # Other warnings are deduplicated only when their normalized text matches.
    return clean, None


class GuiLogDeduplicator:
    """Thread-safe WARN coalescer; summaries are drained by the existing UI tick."""

    def __init__(self, window_s: float = 15.0) -> None:
        self.window_s = float(window_s)
        self._entries: dict[str, dict] = {}
        self._last_ground_category: str | None = None
        self._lock = threading.Lock()

    def process(self, sev: str, text: str, *, now: float | None = None) -> list[tuple[str, str]]:
        normalized, category = normalize_gui_log_line(text)
        if str(sev).lower() != "warn":
            return [(sev, normalized)]
        stamp = time.monotonic() if now is None else float(now)
        key = category or f"text:{normalized}"
        with self._lock:
            ground_changed = False
            if category in ("ground-wait", "ground-stale"):
                ground_changed = category != self._last_ground_category
                self._last_ground_category = category
            entry = self._entries.get(key)
            same_ground_state = category in ("ground-wait", "ground-stale") and not ground_changed
            if (entry is not None and (same_ground_state
                                       or stamp - entry["emitted_at"] < self.window_s)):
                entry["suppressed"] += 1
                entry["last_seen"] = stamp
                return []
            output = []
            if entry is not None and entry["suppressed"]:
                output.append(("warn", f"{entry['text']}（已折叠 {entry['suppressed']} 条重复）"))
            output.append((sev, normalized))
            self._entries[key] = dict(
                text=normalized, emitted_at=stamp, last_seen=stamp, suppressed=0)
            return output

    def flush(self, *, now: float | None = None) -> list[tuple[str, str]]:
        """Emit counts for continuously repeated warnings without adding a timer."""
        stamp = time.monotonic() if now is None else float(now)
        output = []
        with self._lock:
            for entry in self._entries.values():
                if entry["suppressed"] and stamp - entry["emitted_at"] >= self.window_s:
                    output.append((
                        "warn", f"{entry['text']}（已折叠 {entry['suppressed']} 条重复）"))
                    entry["suppressed"] = 0
                    entry["emitted_at"] = stamp
        return output

