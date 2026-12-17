"""Pure marker builders driven by poses and odometry from the simulator."""
import math

from .lidar_model import LidarConfig, sensor_origin
from .scene_geometry import Placement, Shape, label

REFLECTIVE = (0.92, 0.94, 0.96, 1.0)
WORKWEAR = (0.10, 0.19, 0.29, 1.0)
BOOTS = (0.08, 0.09, 0.10, 1.0)
SKIN = (0.69, 0.45, 0.29, 1.0)
YELLOW_HELMET = (1.0, 0.69, 0.05, 1.0)
PPE_PALETTES = (
    ((0.76, 0.94, 0.13, 1.0), YELLOW_HELMET),  # Lime vest
    ((1.0, 0.38, 0.03, 1.0), (0.97, 0.97, 0.95, 1.0)),  # Orange vest, white helmet
    ((0.05, 0.75, 0.84, 1.0), YELLOW_HELMET),  # Cyan vest
    ((0.83, 0.10, 0.12, 1.0), (0.12, 0.34, 0.80, 1.0)),  # Red vest, blue helmet
)
WOOD = (0.53, 0.34, 0.17, 1.0)
CARDBOARD = (0.71, 0.52, 0.30, 1.0)


def build_lidar_fov_markers(pose, floor_z, config: LidarConfig) -> list[Shape]:
    x, y, _ = sensor_origin(pose, floor_z, config)
    rings = []
    for name, radius, width, color in (
        ("effective_range", config.max_range_m, 0.04, (0.88, 0.25, 0.96, 0.55)),
        ("blind_zone", config.min_range_m, 0.025, (1.0, 0.52, 0.12, 0.55)),
    ):
        points = [(radius * math.cos(i * math.tau / 128),
                   radius * math.sin(i * math.tau / 128), 0.0) for i in range(128)]
        rings.append(Shape(name, "line_strip", (x, y, floor_z + 0.06), (width, 0.0, 0.0),
                           color, points=(*points, points[0])))
    return rings


def _limb(placement, name, pivot, lengths, widths, angles, color):
    """Place two segments end to end, pitching the lower one around its hinge."""
    x, y, z = pivot
    pitch = 0.0
    shapes = []
    for section, length, width, angle in zip(("upper", "lower"), lengths, widths, angles):
        pitch += angle
        dx, dz = -length * math.sin(pitch), -length * math.cos(pitch)
        shapes.append(placement.shape(
            f"{name}_{section}", "cube", (x + dx / 2, y, z + dz / 2),
            (width, width, length), color, pitch))
        x, z = x + dx, z + dz
    return shapes, (x, y, z)


def build_humanoid_markers(
    pose: tuple[float, float, float], floor_z: float,
    distance_travelled_m: float, speed_mps: float, *, variant: int = 0, yielding: bool = False,
) -> list[Shape]:
    x, y, yaw = pose
    body = Placement(x, y, floor_z, yaw)
    phase = math.tau * distance_travelled_m / 1.15
    stride = math.sin(phase) if speed_mps > 0.05 or yielding else 0.0
    vest, helmet = PPE_PALETTES[variant % len(PPE_PALETTES)]
    shapes = [
        body.shape("pelvis", "cube", (0, 0, 0.92), (0.21, 0.30, 0.20), WORKWEAR),
        body.shape("vest", "cube", (0, 0, 1.23), (0.24, 0.39, 0.46), vest),
        body.shape("vest_band", "cube", (0, 0, 1.11), (0.25, 0.40, 0.06), REFLECTIVE),
        body.shape("head", "sphere", (0, 0, 1.56), (0.20, 0.19, 0.24), SKIN),
        body.shape("helmet", "sphere", (0, 0, 1.68), (0.24, 0.23, 0.14), helmet),
        body.shape("helmet_brim", "cylinder", (0.027, 0, 1.64), (0.29, 0.24, 0.025), helmet),
        label("badge", "Human", body.point((0, 0, 1.99)), 0.32, color=(1.0, 1.0, 0.85, 1.0)),
    ]
    for side, sign in (("left", 1), ("right", -1)):
        swing = sign * stride
        arm, hand = _limb(body, f"{side}_arm", (0, sign * 0.24, 1.43),
                          (0.27, 0.24), (0.095, 0.078),
                          (0.48 * swing, -0.20 * abs(swing)), WORKWEAR)
        leg, ankle = _limb(body, f"{side}_leg", (0, sign * 0.10, 0.91),
                           (0.42, 0.40), (0.14, 0.115),
                           (-0.51 * swing, 0.57 * max(0.0, -swing)), WORKWEAR)
        shapes.extend(arm + leg)
        shapes.extend([
            body.shape(f"{side}_hand", "sphere", hand, (0.09, 0.08, 0.10), SKIN),
            body.shape(f"{side}_boot", "cube", (ankle[0] + 0.05, ankle[1], ankle[2] - 0.036),
                       (0.24, 0.13, 0.10), BOOTS),
        ])
    return shapes


def build_pallet_markers(pose, floor_z, length, width):
    x, y, yaw = pose
    pallet = Placement(x, y, floor_z, yaw)
    return [
        *(pallet.shape(f"runner_{i}", "cube", (0, i * width / 3, 0.05),
                       (length, width / 9, 0.10), WOOD) for i in (-1, 0, 1)),
        *(pallet.shape(f"board_{i}", "cube", (i * length / 5, 0, 0.124),
                       (length * 0.17, width, 0.048), WOOD) for i in range(-2, 3)),
        pallet.shape("cargo_left", "cube", (0, width * 0.22, 0.47),
                     (length * 0.86, width * 0.42, 0.64), CARDBOARD),
        pallet.shape("cargo_right", "cube", (0, -width * 0.23, 0.37),
                     (length * 0.80, width * 0.42, 0.44), CARDBOARD),
    ]
