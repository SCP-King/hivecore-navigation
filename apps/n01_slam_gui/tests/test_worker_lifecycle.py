"""Behavioral coverage for process ownership and ROS startup failures."""
import builtins
from pathlib import Path
from unittest.mock import Mock

import pytest


@pytest.fixture
def gui(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]))
    import slam_lite_gui as g

    assert g.STATE is builtins._N01_SLAM_GUI_PROCESS_STATE_REGISTRY["state"]
    assert g.WORKER is builtins._N01_SLAM_GUI_ROS_WORKER_REGISTRY["worker"]
    monkeypatch.setattr(g, "STATE", g.AppState())
    monkeypatch.setattr(g, "WORKER", g.RosWorker())
    monkeypatch.setattr(g, "push_log", Mock())
    return g


def test_live_worker_reuse_timeout_and_exit(gui):
    worker = gui.WORKER
    thread = worker.thread = Mock()
    thread.is_alive.return_value = True
    worker.started_monotonic = gui.time.monotonic() - 21
    assert not gui._worker_connected()
    assert "20" in gui.STATE.ros_error
    gui.STATE.ros_error = ""
    worker.start()
    assert worker.thread is thread and gui.STATE.ros_error
    worker.connected.set()
    assert gui._worker_connected()
    worker.start()
    assert worker.thread is thread and not gui.STATE.ros_error
    thread.is_alive.return_value = False
    assert not gui._worker_connected()
    assert gui.STATE.ros_error


def test_executor_registration_failure_is_reported(gui, monkeypatch):
    import ros_bridge as bridge

    worker = gui.WORKER
    monkeypatch.setattr(worker, "_ensure_log_dir_writable", Mock())
    monkeypatch.setattr(worker, "_init_rclpy_idempotent", lambda: None)
    monkeypatch.setattr(bridge, "Node", Mock())
    executor = Mock()
    monkeypatch.setattr(bridge, "SingleThreadedExecutor", lambda: executor)

    def reject(node):
        assert not worker.connected.is_set()
        assert not gui.STATE.ros_ready
        raise RuntimeError("registration failed")

    executor.add_node.side_effect = reject
    worker._run()
    assert "registration failed" in gui.STATE.ros_error
    assert not worker.connected.is_set()
    assert not gui.STATE.ros_ready

    # No SLAM topics are present. Registration alone must establish readiness.
    executor.add_node.side_effect = None
    ready = []

    def check_connection():
        ready.append((worker.connected.is_set(), gui.STATE.ros_ready))
        return False

    monkeypatch.setattr(bridge.rclpy, "ok", check_connection)
    worker._run()
    assert ready == [(True, True)]
