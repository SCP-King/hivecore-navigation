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
