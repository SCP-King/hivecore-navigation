"""Focused unit tests for clean ROS node shutdown races."""

import pytest
from rclpy.executors import ExternalShutdownException

from n01_live_navigation import lifecycle


class _Node:
    def __init__(self):
        self.context = object()
        self.shutdown_called = False
        self.destroyed = False

    def on_shutdown(self):
        self.shutdown_called = True

    def destroy_node(self):
        self.destroyed = True


@pytest.mark.parametrize("error", [
    KeyboardInterrupt(),
    ExternalShutdownException(),
])
def test_spin_node_gracefully_swallows_expected_shutdown_exceptions(monkeypatch, error):
    node = _Node()
    shutdown_calls = []
    monkeypatch.setattr(lifecycle.rclpy, "spin", lambda _node: (_ for _ in ()).throw(error))
    monkeypatch.setattr(lifecycle.rclpy, "ok", lambda **_: True)
    monkeypatch.setattr(lifecycle.rclpy, "try_shutdown", lambda **_: shutdown_calls.append(True))

    lifecycle.spin_node_gracefully(node)

    assert node.shutdown_called is True
    assert node.destroyed is True
    assert shutdown_calls == [True]


def test_spin_node_gracefully_accepts_runtime_error_after_context_shutdown(monkeypatch):
    node = _Node()
    monkeypatch.setattr(
        lifecycle.rclpy, "spin",
        lambda _node: (_ for _ in ()).throw(RuntimeError("context already shutdown")),
    )
    monkeypatch.setattr(lifecycle.rclpy, "ok", lambda **_: False)
    monkeypatch.setattr(
        lifecycle.rclpy, "try_shutdown",
        lambda **_: (_ for _ in ()).throw(AssertionError("shutdown must not be called")),
    )

    lifecycle.spin_node_gracefully(node)

    assert node.shutdown_called is True
    assert node.destroyed is True

@pytest.mark.parametrize("context_ok", [True, False])
def test_spin_node_gracefully_only_suppresses_rcl_errors_after_shutdown(monkeypatch, context_ok):
    node = _Node()

    def fail(_node):
        raise lifecycle.RCLError("publish failed")

    monkeypatch.setattr(lifecycle.rclpy, "spin", fail)
    monkeypatch.setattr(lifecycle.rclpy, "ok", lambda **_: context_ok)
    monkeypatch.setattr(lifecycle.rclpy, "try_shutdown", lambda **_: None)
    if context_ok:
        with pytest.raises(lifecycle.RCLError):
            lifecycle.spin_node_gracefully(node)
    else:
        lifecycle.spin_node_gracefully(node)
    assert node.shutdown_called and node.destroyed


def test_run_node_gracefully_handles_interrupt_during_construction(monkeypatch):
    cleanup = []
    monkeypatch.setattr(lifecycle.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(lifecycle.rclpy, "try_shutdown", lambda: cleanup.append(True))

    def pending_constructor():
        raise KeyboardInterrupt

    lifecycle.run_node_gracefully(pending_constructor)

    assert cleanup == [True]
