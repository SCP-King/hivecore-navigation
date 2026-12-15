"""Shared, traceback-free shutdown handling for long-running ROS nodes."""

import time

import rclpy
from rclpy.executors import Executor
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy


RCLError = _rclpy.RCLError


def _rclpy_ok(node):
    try:
        return bool(rclpy.ok(context=node.context))
    except Exception:
        return False


def _take_message_shutdown(node, exc):
    """Allow Humble's deferred signal handler to invalidate the context."""
    if str(exc) != (
        "Unable to convert call argument to Python object (compile in debug mode for details)"
    ):
        return False
    tb = exc.__traceback__
    while tb.tb_next:
        tb = tb.tb_next
    if tb.tb_frame.f_code is not Executor._take_subscription.__code__:
        return False

    # Only delay this failure path. A conversion error alone cannot prove shutdown.
    try:
        for _ in range(10):
            if not rclpy.ok(context=node.context):
                return True
            time.sleep(0.01)
        return not rclpy.ok(context=node.context)
    except (KeyboardInterrupt, ExternalShutdownException):
        return True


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
    except RCLError:
        if rclpy.ok(context=node.context):
            raise
    except RuntimeError as exc:
        if str(exc) == "context already shutdown" and not rclpy.ok(context=node.context):
            pass
        elif not _take_message_shutdown(node, exc):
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
