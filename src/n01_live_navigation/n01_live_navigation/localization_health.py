"""Pure localization-health policy shared by the GUI and runtime supervisor."""

from __future__ import annotations

import math
from typing import Mapping


OVERLAY_FRESH_S = 5.0
LOW_INLIER_THRESHOLD = 0.5
LOW_INLIER_PERSIST_S = 1.5
RECENT_DRIFT_EVENT_S = 10.0


def _finite_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _age(scene_status: Mapping, key: str, now: float):
    stamp = _finite_float(scene_status.get(key))
    if stamp is None:
        return None
    return max(0.0, float(now) - stamp)


def _is_drift_reason(reason: object) -> bool:
    value = str(reason or "").strip().lower()
    return bool(value and value != "ok" and (
        "drift" in value
        or value in ("pose_jump", "prior_wall_misaligned", "prior_misaligned")
    ))


def active_static_pcd_drift(scene_status, now, *, require_low_inlier=False) -> bool:
    """Return whether the latest fresh overlay sample is an active drift freeze.

    This deliberately has no latch: releasing ``posterior_write_frozen`` clears
    drift immediately, as does a healthy inlier sample when low overlap is
    required by the runtime blocking policy.
    """
    if not isinstance(scene_status, Mapping) or not scene_status:
        return False
    received_age = _age(scene_status, "_received_monotonic", now)
    if received_age is None or received_age > OVERLAY_FRESH_S:
        return False
    if scene_status.get("posterior_write_frozen") is not True:
        return False
    if not _is_drift_reason(scene_status.get("posterior_freeze_reason")):
        return False
    if not require_low_inlier:
        return True
    inlier = _finite_float(scene_status.get("prior_inlier_ratio"))
    return inlier is not None and inlier < LOW_INLIER_THRESHOLD


def compute_localization_health(loc_status, scene_status, now):
    """Return ``(level, short Chinese reason)`` for combined localization health.

    The caller annotates overlay JSON with monotonic receive/event timestamps. This
    keeps the policy deterministic and makes stale or missing overlay evidence
    explicit instead of treating vendor lock alone as healthy.
    """
    loc = loc_status if isinstance(loc_status, Mapping) else {}
    scene = scene_status if isinstance(scene_status, Mapping) else {}
    now = float(now)

    if not scene or _age(scene, "_received_monotonic", now) is None:
        return "UNKNOWN", "静态底图状态未知"
    received_age = _age(scene, "_received_monotonic", now)
    if received_age is None or received_age > OVERLAY_FRESH_S:
        return "DEGRADED", "静态底图状态过期，漂移未知"

    inlier = (_finite_float(scene.get("prior_inlier_ratio"))
              if scene.get("prior_alignment_fresh", True) else None)
    if active_static_pcd_drift(scene, now):
        reason = str(scene.get("posterior_freeze_reason") or "drift")
        return "DRIFT", f"底图漂移冻结({reason})"

    low_since_age = _age(scene, "_low_inlier_since_monotonic", now)
    if (inlier is not None and inlier < LOW_INLIER_THRESHOLD
            and low_since_age is not None
            and low_since_age >= LOW_INLIER_PERSIST_S):
        return "DRIFT", f"重合率持续偏低({inlier * 100:.0f}%)"

    event_age = _age(scene, "_drift_event_monotonic", now)
    if event_age is not None and event_age <= RECENT_DRIFT_EVENT_S:
        return "DEGRADED", "近期检测到静态底图漂移"
    if scene.get("posterior_write_frozen") is True:
        return "DEGRADED", "后验地图写入暂时冻结"

    if scene.get("prior_alignment_fresh") is False:
        return "DEGRADED", "等待新的底图重合评估"

    vendor_locked = (
        str(loc.get("session") or "").lower() == "tracking"
        and loc.get("reloc_ok") is True
    )
    if not vendor_locked:
        return "DEGRADED", "定位后端尚未锁定"
    return "OK", "定位锁定且底图重合正常"

