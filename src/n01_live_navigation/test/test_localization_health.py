from n01_live_navigation.localization_health import (
    active_static_pcd_drift,
    compute_localization_health,
)


def test_static_pcd_drift_clears_immediately_on_recovered_overlay():
    now = 100.0
    overlay = {
        "_received_monotonic": now,
        "posterior_write_frozen": True,
        "posterior_freeze_reason": "stationary_pose_drift",
        "prior_inlier_ratio": 0.12,
    }
    loc = {"session": "tracking", "reloc_ok": True}
    assert active_static_pcd_drift(overlay, now, require_low_inlier=True) is True
    assert compute_localization_health(loc, overlay, now)[0] == "DRIFT"

    overlay["posterior_write_frozen"] = False
    overlay["posterior_freeze_reason"] = "ok"
    overlay["prior_inlier_ratio"] = 0.82
    assert active_static_pcd_drift(overlay, now, require_low_inlier=True) is False
    assert compute_localization_health(loc, overlay, now)[0] == "OK"


def test_runtime_drift_block_clears_on_healthy_inlier_even_before_freeze_release():
    overlay = {
        "_received_monotonic": 50.0,
        "posterior_write_frozen": True,
        "posterior_freeze_reason": "stationary_pose_drift",
        "prior_inlier_ratio": 0.75,
    }
    assert active_static_pcd_drift(overlay, 50.0, require_low_inlier=True) is False


def test_freeze_severity_and_missing_overlap():
    overlay = {
        "_received_monotonic": 50.0,
        "posterior_write_frozen": True,
        "posterior_freeze_reason": "odom_map_drift",
        "prior_inlier_ratio": 0.50,
    }
    assert compute_localization_health({}, overlay, 50.0) == (
        "DEGRADED", "暂缓更新底图（重合率50%，里程计与地图短暂偏差）")
    overlay["prior_inlier_ratio"] = 0.49
    assert not active_static_pcd_drift(overlay, 50.0, require_low_inlier=True)
    assert compute_localization_health({}, overlay, 50.0) == (
        "DEGRADED", "暂缓更新底图（重合率49%，里程计与地图短暂偏差）")
    overlay["prior_inlier_ratio"] = 0.30
    assert active_static_pcd_drift(overlay, 50.0, require_low_inlier=True)
    assert compute_localization_health({}, overlay, 50.0) == (
        "DRIFT", "定位漂移（重合率30%，里程计与地图短暂偏差），请重定位")
    overlay["prior_alignment_fresh"] = False
    assert compute_localization_health({}, overlay, 50.0) == (
        "DEGRADED", "暂缓更新底图（里程计与地图短暂偏差）")
    overlay["posterior_freeze_reason"] = "pose_jump"
    assert compute_localization_health({}, overlay, 50.0) == (
        "DRIFT", "定位漂移（位姿跳变），请重定位")
