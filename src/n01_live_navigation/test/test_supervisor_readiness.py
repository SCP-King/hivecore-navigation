"""Isolated ROS-domain regression: no real robot publishers or subscribers."""
import json,time
import rclpy
from std_msgs.msg import String
from n01_live_navigation.runtime_supervisor import LiveRuntimeSupervisor


def test_supervisor_stage_consistency_and_bridge_heartbeat_expiry(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID','215')
    rclpy.init()
    n=LiveRuntimeSupervisor()
    try:
        b=dict(status='LIVE_SCAN_INPUTS_READY',localization_status_fresh=True,
            robot_pose_receive_fresh=True,pose_scan_anchor_available=True,
            odom_receive_fresh=True,motion_compensation_ready=True,
            sensor_extrinsic_ready=True,cloud_output_fresh=True)
        n.on_bridge(String(data=json.dumps(b)))
        n.body_stamp_ns=n.get_clock().now().nanoseconds;n.body_rx_monotonic=time.monotonic()
        n.static_ready=True;n.robot_feasibility_rx_monotonic=time.monotonic()
        n.robot_feasibility=dict(status='ROTATION_STAGE_READY',candidate_review_ready=True)
        n.publish_health()
        assert n.last_health['navigation_ready']
        assert n.last_health['stages']['C_hive2_candidate_kinematics']['ready_for_review']
        n.bridge_rx_monotonic-=2.
        n.publish_health()
        assert not n.last_health['navigation_ready']
        assert n.last_health['blockers']==['bridge_status_missing_or_stale']
    finally:
        n.destroy_node();rclpy.shutdown()


def test_supervisor_blocks_fresh_frozen_low_inlier_static_pcd_drift(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID','216')
    rclpy.init()
    n=LiveRuntimeSupervisor()
    try:
        b=dict(status='LIVE_SCAN_INPUTS_READY',localization_status_fresh=True,
            robot_pose_receive_fresh=True,pose_scan_anchor_available=True,
            odom_receive_fresh=True,motion_compensation_ready=True,
            sensor_extrinsic_ready=True,cloud_output_fresh=True)
        n.on_bridge(String(data=json.dumps(b)))
        n.body_stamp_ns=n.get_clock().now().nanoseconds;n.body_rx_monotonic=time.monotonic()
        n.static_ready=True
        n.on_static_overlay_status(String(data=json.dumps(dict(
            posterior_write_frozen=True,
            posterior_freeze_reason='stationary_pose_drift',
            posterior_drift_events=262,
            prior_inlier_ratio=.49))))
        n.publish_health()
        assert n.last_health['navigation_ready']
        assert not n.last_health['static_pcd_drift_detected']
        n.on_static_overlay_status(String(data=json.dumps(dict(
            posterior_write_frozen=True, posterior_freeze_reason='stationary_pose_drift',
            prior_inlier_ratio=.30))))
        n.publish_health()
        assert not n.last_health['navigation_ready']
        assert 'static_pcd_drift_detected' in n.last_health['blockers']
        assert n.last_health['static_pcd_drift_detected'] is True
        n.on_static_overlay_status(String(data=json.dumps(dict(
            posterior_write_frozen=True, prior_alignment_fresh=True,
            prior_inlier_ratio=.85, posterior_freeze_reason='stationary_pose_drift'))))
        n.publish_health()
        assert n.last_health['static_pcd_drift_detected'] is True
        n.on_static_overlay_status(String(data=json.dumps(dict(
            posterior_write_frozen=False, prior_alignment_fresh=False))))
        n.publish_health()
        assert 'static_pcd_drift_detected' in n.last_health['blockers']
        n.on_static_overlay_status(String(data=json.dumps(dict(
            posterior_write_frozen=False, prior_alignment_fresh=True, prior_inlier_ratio=.85))))
        n.publish_health()
        assert n.last_health['navigation_ready']
        assert not n.last_health['static_pcd_drift_detected']
    finally:
        n.destroy_node();rclpy.shutdown()
