"""ROS-independent wheel-twist guards and conservative corridor aid."""
from __future__ import annotations

import math
from typing import Sequence


class WheelZuptGuard:
    """Detect sustained wheel standstill with hysteresis and stale fail-safe."""

    def __init__(self) -> None:
        self.stationary = False
        self.last_sample_stamp: float | None = None
        self._candidate_since: float | None = None

    def reset(self) -> None:
        self.stationary = False
        self.last_sample_stamp = None
        self._candidate_since = None

    def update(self, vx: float, vy: float, wz: float, stamp_sec: float) -> bool:
        stamp = float(stamp_sec)
        if (self.last_sample_stamp is not None
                and (stamp < self.last_sample_stamp
                     or stamp - self.last_sample_stamp > 0.5)):
            self.stationary = False
            self._candidate_since = None
        self.last_sample_stamp = stamp

        speed = math.hypot(float(vx), float(vy))
        if not self.stationary:
            candidate = speed < 0.02 and abs(float(wz)) < 0.03
            duration = 0.5
        else:
            candidate = speed > 0.04 or abs(float(wz)) > 0.06
            duration = 0.2

        if not candidate:
            self._candidate_since = None
            return self.stationary
        if self._candidate_since is None:
            self._candidate_since = stamp
        if stamp - self._candidate_since >= duration:
            self.stationary = not self.stationary
            self._candidate_since = None
        return self.stationary

    def is_stationary(self, now_sec: float) -> bool:
        if (self.last_sample_stamp is None
                or float(now_sec) - self.last_sample_stamp > 0.5):
            self.stationary = False
            self._candidate_since = None
        return self.stationary


def compute_degenerate_wheel_correction(
    d_wheel_body_x: float,
    d_lio_map_xy: Sequence[float],
    robot_yaw: float,
    deg_axis_xy: Sequence[float],
    max_wz: float,
    alpha: float = 0.25,
) -> tuple[tuple[float, float], str]:
    """Return a bounded map-XY correction along a corridor's weak axis."""
    distance = float(d_wheel_body_x)
    if abs(distance) <= 0.05 or abs(float(max_wz)) > 0.30:
        return (0.0, 0.0), "INACTIVE"

    ax, ay = float(deg_axis_xy[0]), float(deg_axis_xy[1])
    norm = math.hypot(ax, ay)
    if norm <= 1e-12:
        return (0.0, 0.0), "INACTIVE"
    ax, ay = ax / norm, ay / norm

    wheel_x = distance * math.cos(float(robot_yaw))
    wheel_y = distance * math.sin(float(robot_yaw))
    innovation = ((wheel_x - float(d_lio_map_xy[0])) * ax
                  + (wheel_y - float(d_lio_map_xy[1])) * ay)
    if abs(innovation) > max(0.10, 0.20 * abs(distance)):
        return (0.0, 0.0), "SLIP_REJECTED"

    clamped = max(-0.10, min(0.10, innovation)) * float(alpha)
    return (clamped * ax, clamped * ay), "WHEEL_CORRIDOR_AID"
