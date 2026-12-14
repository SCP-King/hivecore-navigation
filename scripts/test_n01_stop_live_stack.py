import importlib.util
import signal
import unittest
from pathlib import Path
from unittest.mock import patch


SCRIPT = Path(__file__).with_name("n01_stop_live_stack.py")
SPEC = importlib.util.spec_from_file_location("n01_stop_live_stack", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class ScopedN01CleanupTests(unittest.TestCase):
    def test_preserves_scan_bridge_owned_by_upstream_slam(self):
        with patch.object(MODULE, "process_cmdline", return_value=[
            "/home/demo/lyy/hivecore-navigation/install/n01_live_navigation/lib/"
            "n01_live_navigation/n01_live_scan_bridge"
        ]):
            self.assertEqual(MODULE.is_managed_process(1234), (False, None))

    def test_matches_navigation_display_and_reference_executables(self):
        for name in ('n01_environment_display','n01_realtime_reference'):
            with self.subTest(name=name), patch.object(MODULE, 'process_cmdline', return_value=[
                '/home/demo/lyy/hivecore-navigation/install/n01_live_navigation/lib/n01_live_navigation/'+name]):
                self.assertEqual(MODULE.is_managed_process(1234), (True,name))

    def test_matches_consistency_and_command_logger_orphans(self):
        for name in ("n01_perception_consistency", "n01_run_cmd_logger"):
            with self.subTest(name=name), patch.object(
                MODULE, "process_cmdline", return_value=[f"/opt/n01/bin/{name}"]
            ):
                self.assertEqual(MODULE.is_managed_process(1234), (True, name))

    def test_matches_scan_planner_but_not_other_planners(self):
        with patch.object(MODULE, "process_cmdline", return_value=[
            "/home/demo/lyy/hivecore-navigation/install/scan_planner/lib/"
            "scan_planner/scan_planner_node"
        ]):
            self.assertEqual(MODULE.is_managed_process(1234), (True, "scan_planner_node"))
        with patch.object(MODULE, "process_cmdline", return_value=[
            "/opt/ros/humble/lib/nav2_controller/controller_server"
        ]):
            self.assertEqual(MODULE.is_managed_process(1234), (False, None))

    def test_graceful_stop_signals_only_launch_parent(self):
        with patch.object(MODULE, "proc_stat", return_value={"pgrp": 1234, "state": "S"}), \
             patch.object(MODULE, "is_managed_process", return_value=(True, "n01 live launch parent")), \
             patch.object(MODULE.os, "kill") as kill, \
             patch.object(MODULE, "signal_group") as signal_group, \
             patch.object(MODULE, "wait_group_gone", return_value=[]):
            self.assertEqual(MODULE.stop_group(1234), [])
            kill.assert_called_once_with(1234, signal.SIGINT)
            signal_group.assert_not_called()

    def test_parent_sigint_permission_error_returns_live_group(self):
        with patch.object(MODULE, "proc_stat", return_value={"pgrp": 1234, "state": "S"}), \
             patch.object(MODULE, "is_managed_process", return_value=(True, "n01 live launch parent")), \
             patch.object(MODULE.os, "kill", side_effect=PermissionError), \
             patch.object(MODULE, "group_members", return_value=[1234, 1235]), \
             patch.object(MODULE, "wait_group_gone") as wait_group, \
             patch("sys.stderr") as stderr:
            self.assertEqual(MODULE.stop_group(1234), [1234, 1235])
            wait_group.assert_not_called()
            self.assertIn("permission denied signalling launch PID 1234", "".join(
                call.args[0] for call in stderr.write.call_args_list
            ))

    def test_matches_only_n01_ros2_launch_parent(self):
        with patch.object(MODULE, "process_cmdline", return_value=[
            "/usr/bin/python3", "/opt/ros/humble/bin/ros2", "launch",
            "n01_live_navigation", "live_scan.launch.py"
        ]):
            self.assertEqual(MODULE.is_managed_process(1234), (True, "n01 live launch parent"))

    def test_never_matches_independent_localization_adapter(self):
        with patch.object(MODULE, "process_cmdline", return_value=[
            "/home/demo/lyy/hivecore-navigation/install/n01_live_navigation/lib/"
            "n01_live_navigation/n01_localization_adapter"
        ]):
            self.assertEqual(MODULE.is_managed_process(1234), (False, None))


    def test_process_cmdline_splits_procfs_nul_delimiters(self):
        with patch.object(MODULE.Path, "read_bytes", return_value=b"/usr/bin/demo" + bytes([0]) + b"--flag" + bytes([0])):
            self.assertEqual(MODULE.process_cmdline(1234), ["/usr/bin/demo", "--flag"])

    def test_proc_stat_extracts_process_group(self):
        stat_line = "123 (ros2 launch) S 1 123 123 0 -1 0 0 0 0 0 0 0 0 0 20 0 1 0 0"
        with patch.object(MODULE.Path, "read_text", return_value=stat_line):
            parsed = MODULE.proc_stat(123)
        self.assertEqual(parsed["state"], "S")
        self.assertEqual(parsed["pgrp"], 123)
        self.assertEqual(parsed["session"], 123)

    def test_matches_only_n01_rviz_config(self):
        with patch.object(MODULE, "process_cmdline", return_value=[
            "/opt/ros/humble/lib/rviz2/rviz2", "-d",
            "/home/demo/lyy/hivecore-navigation/install/share/"
            "n01_live_navigation/rviz/n01_live_navigation.rviz"
        ]):
            self.assertEqual(MODULE.is_managed_process(1234), (True, "N-01 RViz"))


if __name__ == "__main__":
    unittest.main()
