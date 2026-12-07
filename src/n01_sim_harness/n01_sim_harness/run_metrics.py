"""Measurements accumulated at the plant step rate."""
from dataclasses import dataclass
import math
from typing import Optional


@dataclass
class MotionMetrics:
    last_speed_mps: float = 0.0
    max_speed_mps: float = 0.0
    max_accel_mps2: float = 0.0
    max_cruise_accel_mps2: float = 0.0
    max_brake_decel_mps2: float = 0.0
    max_displacement_m: float = 0.0
    max_heading_change_deg: float = 0.0
    hold_started_s: Optional[float] = None
    safe_hold_s: float = 0.0

    def update_speed(self, speed_mps, dt):
        accel = (speed_mps - self.last_speed_mps) / dt
        self.max_speed_mps = max(self.max_speed_mps, speed_mps)
        self.max_accel_mps2 = max(self.max_accel_mps2, abs(accel))
        if self.last_speed_mps > 0.02 and accel > 0:
            self.max_cruise_accel_mps2 = max(self.max_cruise_accel_mps2, accel)
        if accel < 0:
            self.max_brake_decel_mps2 = max(self.max_brake_decel_mps2, -accel)
        self.last_speed_mps = speed_mps
        return accel

    def update_pose(self, start, pose):
        self.max_displacement_m = max(self.max_displacement_m,
                                      math.hypot(pose[0] - start[0], pose[1] - start[1]))
        yaw = pose[2] - start[2]
        self.max_heading_change_deg = max(self.max_heading_change_deg,
                                            abs(math.degrees(math.atan2(math.sin(yaw), math.cos(yaw)))))

    def update_hold(self, elapsed_s, blocked_and_safe, yaw_rate_radps):
        if blocked_and_safe and self.last_speed_mps <= 1e-6 and abs(yaw_rate_radps) <= 1e-6:
            if self.hold_started_s is None:
                self.hold_started_s = elapsed_s
            self.safe_hold_s = elapsed_s - self.hold_started_s
        else:
            self.hold_started_s = None
            self.safe_hold_s = 0.0
