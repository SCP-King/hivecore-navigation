"""Deterministic 50 Hz 4WS kinematic plant with optional non-idealities."""
from __future__ import annotations
import math
import numpy as np


DEFAULT_LOCALIZATION_JITTER_TAU_S = 20.0


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class FourWSKinematics:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, steering_tau_s=0.0,
                 pivot_eccentricity_x_m=0.0, drift_std_m=0.0, seed=1, *, initial_steering=None, signed_fk=False, omega_max=1.57,
                 localization_jitter_std_m=0.0,
                 localization_jitter_tau_s=DEFAULT_LOCALIZATION_JITTER_TAU_S):
        self.signed_fk = signed_fk
        self.omega_max = omega_max
        self.drive_rates = np.zeros(4)
        self.pose = np.array([x, y, yaw], dtype=float)
        self.steering = np.array([0.0] * 4 if initial_steering is None else initial_steering, dtype=float)
        if self.steering.shape != (4,) or not np.isfinite(self.steering).all():
            raise ValueError("initial_steering must contain four finite angles in radians")
        self._hold_initial = initial_steering is not None
        self.steering_rates = np.zeros(4, dtype=float)
        self.steering_tau_s = max(0.0, float(steering_tau_s))
        self.pivot_eccentricity_x_m = float(pivot_eccentricity_x_m)
        self.drift_std_m = max(0.0, float(drift_std_m))
        self.localization_jitter_std_m = max(0.0, float(localization_jitter_std_m))
        self.localization_jitter_tau_s = float(localization_jitter_tau_s)
        if not math.isfinite(self.localization_jitter_tau_s) or self.localization_jitter_tau_s <= 0:
            raise ValueError("localization_jitter_tau_s must be finite and positive")
        self.rng = np.random.default_rng(seed)
        self.localization_drift = np.zeros(2)
        self.localization_jitter = np.zeros(2)
        self.last_twist = np.zeros(2)

    @staticmethod
    def fallback_inverse(vx, wz):
        xs = np.array([0.28, 0.28, -0.28, -0.28])
        ys = np.array([0.135, -0.135, 0.135, -0.135])
        return np.arctan2(wz * xs, vx - wz * ys)

    def inverse(self, vx, wz):
        try:
            from n01_live_navigation.hive2_kinematics import inverse
            return np.asarray(inverse((vx, 0.0, wz), self.steering, self.steering_rates)[0])
        except (ImportError, OSError, ValueError):
            return self.fallback_inverse(vx, wz)

    def step(self, vx, wz, dt=0.02):
        if not all(math.isfinite(v) for v in (vx, wz, dt)) or dt <= 0:
            raise ValueError("invalid kinematic input")
        # Preserve the preset during DDS discovery and idle startup.
        if vx or wz:
            self._hold_initial = False
        if self.signed_fk:
            if self._hold_initial:
                return self.pose.copy(), self.steering.copy()
            self.steering, self.steering_rates, self.drive_rates, twist, _, _ = signed_step(
                self.steering, self.steering_rates, vx, wz, self.steering_tau_s, self.omega_max, dt)
            local_vx, local_vy, actual_wz = twist
        else:
            target = self.steering if self._hold_initial else self.inverse(vx, wz)
            previous = self.steering.copy()
            alpha = 1.0 if self.steering_tau_s <= 0 else 1.0 - math.exp(-dt / self.steering_tau_s)
            self.steering += alpha * np.array([_wrap(a - b) for a, b in zip(target, self.steering)])
            self.steering_rates = (self.steering - previous) / dt
            # Steering lag attenuates yaw while preserving requested longitudinal speed.
            demand = float(np.linalg.norm(target))
            response = 1.0 if demand < 1e-7 else min(1.0, float(np.linalg.norm(self.steering)) / demand)
            actual_wz = wz * response
            # A body reference offset from the instantaneous pivot traces a small arc.
            local_vx = vx
            local_vy = self.pivot_eccentricity_x_m * actual_wz
        yaw_mid = self.pose[2] + 0.5 * actual_wz * dt
        self.pose[0] += (local_vx * math.cos(yaw_mid) - local_vy * math.sin(yaw_mid)) * dt
        self.pose[1] += (local_vx * math.sin(yaw_mid) + local_vy * math.cos(yaw_mid)) * dt
        self.pose[2] = _wrap(self.pose[2] + actual_wz * dt)
        if self.drift_std_m:
            self.localization_drift += self.rng.normal(0.0, self.drift_std_m * math.sqrt(dt), 2)
        if self.localization_jitter_std_m:
            decay = math.exp(-dt / self.localization_jitter_tau_s)
            sigma_step = self.localization_jitter_std_m * math.sqrt(max(0.0, 1.0 - decay * decay))
            self.localization_jitter = decay * self.localization_jitter + self.rng.normal(0.0, sigma_step, 2)
        self.last_twist[:] = (local_vx, actual_wz)
        return self.pose.copy(), self.steering.copy()

    def localization_pose(self):
        value = self.pose.copy()
        value[:2] += self.localization_drift + self.localization_jitter
        return value

def signed_step(q, rates, v, w, tau, limit, dt):
    """One research-only 4WS integration step. SDK errors must not fall back silently."""
    from n01_live_navigation.hive2_kinematics import Hive2Geometry, inverse, forward
    geometry = Hive2Geometry()
    command = (v, 0., w)
    target, _ = inverse(command, q, rates, geometry)
    delta = (target - q) * (-math.expm1(-dt/tau) if tau else 1.)
    if limit is not None:
        delta = np.clip(delta, -limit*dt, limit*dt)
    current = q + delta
    qdot = delta/dt if tau or limit is not None else np.zeros(4)
    sample = q + delta/2 if tau or limit is not None else current
    _, drive = inverse(command, sample, qdot, geometry)
    twist, residual = forward(sample, qdot, drive, geometry)
    return current, qdot, drive, twist, residual, target
