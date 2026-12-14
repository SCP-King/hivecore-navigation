"""Shared, traceback-free shutdown handling for long-running ROS nodes."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy


RCLError = _rclpy.RCLError


def _rclpy_ok(node):
    try:
        return bool(rclpy.ok(context=node.context))
    except Exception:
        return False


def _warn_cleanup(node, action, exc):
    """Best-effort cleanup diagnostics must never create a shutdown traceback."""
    try:
        node.get_logger().warning(f"shutdown {action} failed: {exc}")
    except Exception:
        pass


def spin_node_gracefully(node):
    """Spin and tear down *node* cleanly after SIGINT/SIGTERM/context shutdown.

    A node may expose an ``on_shutdown()`` hook for flushing files or stopping
    private executor threads.  The hook runs before node destruction.  Runtime
    errors are treated as shutdown races only after the rclpy context is no
    longer valid; unrelated runtime errors still propagate.
    """
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RCLError, RuntimeError):
        if _rclpy_ok(node):
            raise
    finally:
        hook = getattr(node, "on_shutdown", None)
        if callable(hook):
            try:
                hook()
            except Exception as exc:
                _warn_cleanup(node, "hook", exc)
        try:
            node.destroy_node()
        except Exception as exc:
            _warn_cleanup(node, "node destruction", exc)
        if _rclpy_ok(node):
            try:
                rclpy.try_shutdown(context=node.context)
            except (KeyboardInterrupt, ExternalShutdownException, RCLError, RuntimeError):
                pass


def run_node_gracefully(factory, args=None):
    """Handle a launch stop during constructor work as well as during spin."""
    try:
        rclpy.init(args=args)
        node = factory()
    except (KeyboardInterrupt, ExternalShutdownException):
        rclpy.try_shutdown()
        return
    except RCLError:
        if rclpy.ok():
            rclpy.try_shutdown()
            raise
        return
    except Exception:
        rclpy.try_shutdown()
        raise
    spin_node_gracefully(node)
