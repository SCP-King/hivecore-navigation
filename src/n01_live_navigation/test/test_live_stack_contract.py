import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]


class LiveStackContractTests(unittest.TestCase):
    def test_scan_grid_map_pairs_cloud_and_sensor_pose_by_exact_stamp(self):
        header = (ROOT / "src/scan_planner/plan_env/include/plan_env/grid_map.h").read_text()
        source = (ROOT / "src/scan_planner/plan_env/src/grid_map.cpp").read_text()
        self.assertIn("ExactTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>", header)
        self.assertIn("cloudPoseCallback", header)
        self.assertIn("sync_cloud_pose_", source)
        self.assertIn("static_status_pub_", header)
        self.assertIn("publishStaticOverlayStatus(bool ready", header)
        self.assertIn("static_inflation.hpp", header)
        self.assertIn("plan_env_detail::markMergedStaticInflationRows", source)
        self.assertIn("sensorPoseCallback(pose);", source)
        self.assertIn("cloudCallback(cloud);", source)
        self.assertNotIn(
            '\\n    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>',
            source,
        )

    def test_bspline_visualizer_uses_actual_headerless_message_contract(self):
        message = (ROOT / "src/scan_planner/scan_planner_msgs/msg/Bspline.msg").read_text()
        monitor = (ROOT / "src/n01_live_navigation/n01_live_navigation/trajectory_monitor.py").read_text()
        self.assertIn("int32 order", message)
        self.assertIn("builtin_interfaces/Time start_time", message)
        bspline_callback = monitor.split("def on_bspline", 1)[1].split("\\ndef main", 1)[0]
        self.assertNotIn("msg.header", bspline_callback)
        self.assertIn("msg.traj_id", bspline_callback)

    def test_bridge_uses_robot_pose_interpolation_and_only_sensor_mount_tf(self):
        bridge = (ROOT / "src/n01_live_navigation/n01_live_navigation/live_scan_bridge.py").read_text()
        launch = (ROOT / "src/n01_live_navigation/launch/live_scan.launch.py").read_text()
        supervisor = (ROOT / "src/n01_live_navigation/n01_live_navigation/runtime_supervisor.py").read_text()
        self.assertIn('"pose_topic": "/n01/localization/pose"', launch)
        self.assertIn('"odom_topic": "/odom"', launch)
        self.assertIn('"odom_child_frame": "base_link"', launch)
        self.assertIn('"body_frame": "base_link"', launch)
        self.assertIn('"planner_body_frame": "base_link"', launch)
        self.assertIn('"body_to_ground_m"', launch)
        self.assertIn("planner_body_frame", bridge)
        self.assertIn("body_to_planner", bridge)
        self.assertIn("planner_body_tf_unavailable", bridge)
        self.assertIn("self.pose_fusion.pose(", bridge)
        self.assertIn("scan_output_is_fresh(", bridge)
        self.assertIn("max_latest_scan_lag_s", bridge)
        self.assertIn("def _publish_live_body_pose(", bridge)
        self.assertIn("scan_body_pose_pub", bridge)
        self.assertIn('"/body_pose"', bridge)
        self.assertIn("def on_odometry(", bridge)
        self.assertIn("odom_receive_fresh", supervisor)
        self.assertIn("interpolate_pose(", bridge)
        self.assertIn("compose_transform(", bridge)
        self.assertIn("self.body_frame, self.cloud_frame, scan_time", bridge)
        self.assertNotIn("self.map_frame, self.cloud_frame, scan_time", bridge)
        self.assertNotIn("map_to_base_footprint_tf_not_observed", supervisor)
        self.assertIn("sensor_extrinsic_ready", supervisor)

    def test_bridge_is_latest_only_and_reports_scan_pose_timestamp_alignment(self):
        bridge = (ROOT / "src/n01_live_navigation/n01_live_navigation/live_scan_bridge.py").read_text()
        launch = (ROOT / "src/n01_live_navigation/launch/live_scan.launch.py").read_text()
        config = (ROOT / "src/n01_live_navigation/config/live_scan.yaml").read_text()
        self.assertIn('"queue_policy": "latest_only_exact_scan_stamp"', bridge)
        self.assertIn('"pose_scan_skew_s"', bridge)
        self.assertIn('"pose_scan_bracket_available"', bridge)
        self.assertIn('"pose_scan_anchor_available"', bridge)
        self.assertNotIn("pose_interpolation_max_gap_s", bridge)
        self.assertIn('"max_pose_stamp_age_s": 5.0', launch)
        self.assertIn('"max_pose_anchor_delta_s": 5.0', launch)
        self.assertIn('"max_live_body_pose_anchor_delta_s": 5.0', launch)
        self.assertIn("max_live_body_pose_anchor_delta", bridge)
        self.assertIn('"max_pending_clouds": 3', launch)
        self.assertIn('"max_cloud_age_s": 3.0', launch)
        self.assertIn('"max_tf_wait_s": 3.0', launch)
        self.assertIn('max_pose_stamp_age_s: 5.0', config)
        self.assertIn('max_latest_scan_lag_s: 3.0', config)
        self.assertIn('max_cloud_age_s: 3.0', config)
        self.assertIn('max_tf_wait_s: 3.0', config)
        self.assertIn('body_pose_publish_period_s: 0.05', config)
        self.assertIn('max_pose_anchor_delta_s: 5.0', config)
        self.assertIn('max_live_body_pose_anchor_delta_s: 5.0', config)
        self.assertIn('odom_interpolation_max_gap_s: 0.5', config)
        self.assertIn('odom_cache_size: 512', config)
        self.assertIn('max_pending_clouds: 3', config)
        self.assertIn('self.counts["drop_superseded"] += len(self.pending_clouds)', bridge)

    def test_live_navigation_remains_non_actuating(self):
        package = ROOT / "src/n01_live_navigation/n01_live_navigation"
        combined = "\n".join(path.read_text() for path in package.glob("*.py"))
        self.assertNotIn('create_publisher(Twist, "/cmd_vel"', combined)
        self.assertNotIn('create_publisher(Twist, "/cmd_wheel"', combined)
        self.assertIn('"actuator_output": "DISABLED"', combined)
        self.assertIn('"safety_authorization": "NEVER"', combined)
        safety = (ROOT / "src/n01_live_navigation/n01_live_navigation/safety_supervisor.py").read_text()
        self.assertIn("evaluate_safety_gate(", safety)
        self.assertIn('"/n01/live_navigation/safety_status"', safety)

    def test_static_pcd_is_retained_once_for_late_joining_consumers(self):
        provider = (ROOT / "src/n01_static_map/n01_static_map/static_map_node.py").read_text()
        grid_map = (ROOT / "src/scan_planner/plan_env/src/grid_map.cpp").read_text()
        self.assertIn("DurabilityPolicy.TRANSIENT_LOCAL", provider)
        self.assertIn("rclcpp::QoS(1).reliable().transient_local()", grid_map)
        self.assertNotIn("create_timer(1.0 / self._publish_rate", provider)

    def test_dynamic_tracker_rejects_stale_and_out_of_order_cloud_stamps(self):
        tracker = (ROOT / "src/n01_live_navigation/n01_live_navigation/dynamic_obstacle_tracker.py").read_text()
        core = (ROOT / "src/n01_live_navigation/n01_live_navigation/core.py").read_text()
        self.assertIn("sensor_cloud_stamp_gate(", tracker)
        self.assertIn("OUT_OF_ORDER_CLOUD", tracker)
        self.assertIn("cloud_stamp_not_monotonic", core)
        self.assertIn('"max_cloud_age_s": 3.0', (ROOT / "src/n01_live_navigation/launch/live_scan.launch.py").read_text())

    def test_global_map_cloud_is_not_clipped_by_sensor_origin_range(self):
        tracker = (ROOT / "src/n01_live_navigation/n01_live_navigation/dynamic_obstacle_tracker.py").read_text()
        self.assertIn("decode_pointcloud_xyz(msg, self.max_points, None)", tracker)

    def test_observer_nodes_are_launch_gated_and_headless_script_disables_them(self):
        launch = (ROOT / "src/n01_live_navigation/launch/live_scan.launch.py").read_text()
        script = (ROOT / "scripts/n01_navigation.sh").read_text()
        self.assertIn('DeclareLaunchArgument("enable_observer_nodes", default_value="true"', launch)
        self.assertEqual(
            launch.count("condition=IfCondition(LaunchConfiguration('enable_observer_nodes'))"),
            2,
        )
        self.assertIn('"${N01_NAV_OBSERVERS:-false}" != "true"', script)
        self.assertIn("launch_args+=(enable_observer_nodes:=false)", script)

    def test_rviz_goal_tool_targets_fail_closed_goal_gate_input(self):
        rviz = (ROOT / "src/n01_live_navigation/rviz/n01_live_navigation.rviz").read_text()
        gate = (ROOT / "src/n01_live_navigation/n01_live_navigation/goal_gate.py").read_text()
        self.assertIn("Value: /move_base_simple/goal", rviz)
        self.assertIn('PoseStamped, "/move_base_simple/goal"', gate)

    def test_native_scan_supports_offline_overlay_and_realtime_mapping(self):
        launch = (ROOT / "src/n01_live_navigation/launch/live_scan.launch.py").read_text()
        self.assertIn('"grid_map.static_cloud_enabled": map_mode == "offline"', launch)
        self.assertIn('map_mode not in ("offline", "realtime")', launch)
        self.assertIn('"/grid_map/static_occupancy"', launch)
        self.assertIn('n01_live_dynamic_obstacle_tracker', launch)
        self.assertIn('n01_live_safety_supervisor', launch)
        self.assertIn('n01_hive2_trajectory_monitor', launch)


if __name__ == "__main__":
    unittest.main()


class LocalizationBackendDecouplingTests(unittest.TestCase):
    def test_navigation_bridge_uses_only_normalized_localization_inputs(self):
        bridge = (ROOT / "src/n01_live_navigation/n01_live_navigation/live_scan_bridge.py").read_text()
        launch = (ROOT / "src/n01_live_navigation/launch/live_scan.launch.py").read_text()
        self.assertIn('"pose_topic": "/n01/localization/pose"', launch)
        self.assertIn('"status_topic": "/n01/localization/status"', launch)
        self.assertNotIn("/loc_status", bridge)
        self.assertNotIn('"/robot_pose"', bridge)
        self.assertNotIn("hivecore_slam3d", bridge)

    def test_adapter_discovers_external_type_and_maps_verified_lite_fields(self):
        adapter = (ROOT / "src/n01_live_navigation/n01_live_navigation/localization_adapter.py").read_text()
        self.assertIn('"/loc_status"', adapter)
        self.assertIn("get_topic_names_and_types", adapter)
        self.assertIn("get_message(type_name)", adapter)
        self.assertIn('"reloc_ok":"reloc_ok"', adapter)
        self.assertIn('"session":"session"', adapter)
        self.assertIn('values["reloc_ok"] == "true"', adapter)
        self.assertIn("status_mapping_valid", adapter)
        self.assertIn("readiness_semantics", adapter)
        self.assertNotIn("hivecore_slam3d", adapter)
        self.assertNotIn("from hivecore", adapter)

    def test_adapter_converts_known_frame_and_uses_reliable_deep_qos(self):
        adapter = (ROOT / "src/n01_live_navigation/n01_live_navigation/localization_adapter.py").read_text()
        callback = adapter.split("    def on_pose(self, message):", 1)[1].split("    def report_pose_stats", 1)[0]
        self.assertIn("self.pose_pub.publish(message)", callback)
        self.assertIn("self.source_from_output()", callback)
        self.assertIn("if issues:", callback)
        self.assertNotIn("reloc_ok", callback)
        self.assertIn("ReliabilityPolicy.RELIABLE", adapter)
        self.assertIn("depth=pose_qos_depth", adapter)
        self.assertIn('"pose_qos_depth": 50', adapter)
        self.assertIn('"invalid_stamp": 0', adapter)
        self.assertIn("pose_forward_stats", adapter)

    def test_adapter_profile_uses_vendor_topics_only_at_boundary(self):
        profile = (ROOT / "src/n01_live_navigation/config/slam3d_lite_adapter.yaml").read_text()
        self.assertIn("status_input_topic: /loc_status", profile)
        self.assertIn("pose_input_topic: /n01/vendor_localization/pose_raw", profile)
        self.assertIn("output_pose_child_frame: base_link", profile)
        self.assertIn("status_output_topic: /n01/localization/status", profile)
        self.assertIn("pose_output_topic: /n01/localization/pose", profile)
        self.assertIn('"reloc_fitness":"reloc_fitness"', profile)
        self.assertIn('"session":"tracking"', profile)


class LivePlanningAcceptanceContractTests(unittest.TestCase):
    def test_live_launch_has_process_lock_and_ros_graph_duplicate_guard(self):
        launch = (ROOT / "src/n01_live_navigation/launch/live_scan.launch.py").read_text()
        self.assertIn("fcntl.flock", launch)
        self.assertIn("ROS_DOMAIN_ID", launch)
        self.assertIn("ros2", launch)
        self.assertIn("_guard_single_live_stack", launch)
        self.assertIn("Refusing to start a second N-01 live navigation stack", launch)

    def test_goal_gate_publishes_waiting_heartbeat_before_any_goal(self):
        gate = (ROOT / "src/n01_live_navigation/n01_live_navigation/goal_gate.py").read_text()
        self.assertIn("self.create_timer(0.5, self.publish_heartbeat)", gate)
        self.assertIn('"event": "heartbeat"', gate)
        self.assertIn('"reason": (', gate)
        self.assertIn('"waiting_for_goal"', gate)
        self.assertIn('"event": "goal_evaluated"', gate)

    def test_acceptance_distinguishes_goal_input_gate_and_planner_output(self):
        acceptance = (ROOT / "src/n01_live_navigation/n01_live_navigation/acceptance.py").read_text()
        for marker in (
            '"/move_base_simple/goal"',
            '"/n01/live_navigation/goal_gate_status"',
            '"/n01/live_navigation/goal_gated"',
            '"/planning/bspline"',
            '"/planning/data_display"',
            "duplicate_managed_nodes",
            "WAITING_FOR_RVIZ_GOAL",
            "GOAL_REJECTED_OR_NOT_ACCEPTED",
            "GOAL_FORWARDED_WAITING_FOR_NATIVE_SCAN_BSPLINE",
            "NATIVE_SCAN_BSPLINE_RECEIVED",
            '"execution_authorized": False',
        ):
            self.assertIn(marker, acceptance)

    def test_one_command_acceptance_never_publishes_actuator_commands(self):
        script = (ROOT / "scripts/run_n01_planning_acceptance.sh").read_text()
        lifecycle = (ROOT / "scripts/n01_navigation.sh").read_text()
        stopper = (ROOT / "scripts/n01_stop_live_stack.py").read_text()
        self.assertIn('LIFECYCLE="$ROOT/scripts/n01_navigation.sh"', script)
        self.assertIn("trap cleanup_navigation EXIT", script)
        self.assertIn("n01_navigation_acceptance", script)
        self.assertIn("launcher=(nohup setsid env --default-signal=INT,QUIT)", lifecycle)
        self.assertIn('"${launcher[@]}" ros2 launch n01_live_navigation live_scan.launch.py', lifecycle)
        self.assertIn('*) usage; exit 2 ;;', lifecycle)
        self.assertIn('case "${1:-}" in', lifecycle)
        self.assertIn('stop) stop_stack ;;', lifecycle)
        self.assertIn("os.killpg(pgid, sig)", stopper)
        self.assertIn("SIGKILL (isolated N-01 process group only)", stopper)
        self.assertIn("ACTUATOR_OUTPUT=DISABLED", script)
        self.assertIn("EXECUTION_AUTHORIZED=false", script)
        self.assertNotIn("ros2 topic pub", script)
        self.assertNotIn("/cmd_vel", script)
        self.assertNotIn("/cmd_wheel", script)
