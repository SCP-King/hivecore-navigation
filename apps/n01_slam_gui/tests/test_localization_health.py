"""Focused tests for combined vendor/static-PCD localization health."""

import sys
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "n01_live_navigation"))

from n01_live_navigation.localization_health import compute_localization_health  # noqa: E402


NOW = 100.0
LOCKED = {"session": "tracking", "reloc_ok": True}


def scene(**updates):
    value = {
        "_received_monotonic": NOW - 0.2,
        "posterior_write_frozen": False,
        "posterior_freeze_reason": "ok",
        "posterior_drift_events": 0,
        "prior_inlier_ratio": 0.86,
    }
    value.update(updates)
    return value


def test_health_ok_requires_vendor_lock_and_fresh_clear_overlay():
    assert compute_localization_health(LOCKED, scene(), NOW)[0] == "OK"


def test_health_degraded_for_recent_drift_event():
    status = scene(_drift_event_monotonic=NOW - 2.0, posterior_drift_events=3)
    level, reason = compute_localization_health(LOCKED, status, NOW)
    assert level == "DEGRADED"
    assert "近期" in reason


def test_health_drift_for_fresh_frozen_drift():
    status = scene(posterior_write_frozen=True,
                   posterior_freeze_reason="stationary_pose_drift",
                   prior_inlier_ratio=0.10)
    assert compute_localization_health(LOCKED, status, NOW)[0] == "DRIFT"


def test_health_drift_for_persistently_low_inlier():
    status = scene(prior_inlier_ratio=0.42,
                   _low_inlier_since_monotonic=NOW - 2.0)
    assert compute_localization_health(LOCKED, status, NOW)[0] == "DRIFT"


def test_health_missing_is_unknown_and_stale_is_not_ok():
    assert compute_localization_health(LOCKED, {}, NOW)[0] == "UNKNOWN"
    level, reason = compute_localization_health(
        LOCKED, scene(_received_monotonic=NOW - 6.0), NOW)
    assert level == "DEGRADED"
    assert "漂移未知" in reason


def test_vendor_locked_but_drifting_is_never_ok():
    status = scene(posterior_write_frozen=True,
                   posterior_freeze_reason="prior_wall_misaligned",
                   prior_inlier_ratio=0.10)
    level, _ = compute_localization_health(LOCKED, status, NOW)
    assert level == "DRIFT"



def test_high_overlap_freeze_reports_chinese_reason():
    status = scene(posterior_write_frozen=True, prior_inlier_ratio=0.78)
    for code, label in (
        ("odom_map_drift", "里程计与地图短暂偏差"),
        ("stationary_pose_drift", "静止位姿微小抖动"),
        ("rotation_smear_guard", "旋转防重影保护"),
    ):
        status["posterior_freeze_reason"] = code
        assert compute_localization_health(LOCKED, status, NOW) == (
            "DEGRADED", f"暂缓更新底图（重合率78%，{label}）")
    for code in ("prior_wall_misaligned", "prior_misaligned"):
        status["posterior_freeze_reason"] = code
        assert compute_localization_health(LOCKED, status, NOW) == (
            "DRIFT", "定位漂移（重合率78%，实时激光与底图墙面错位），请重定位")
