"""Vectorized horizontal visibility and vertical returns for the simulated Mid-360."""
from dataclasses import dataclass
import math

import numpy as np

BODY_HEIGHT_M = 0.775
_OBSTACLE_HEIGHT_M = {"temp_pallet": 0.75, "agv": 1.25, "r3_agv": 1.25, "pedestrian": 1.75}
_STATIC_HEIGHT_M = 2.8


@dataclass(frozen=True)
class LidarConfig:
    offset_x_m: float = 0.295
    offset_y_m: float = 0.0
    offset_z_m: float = 0.146366
    pitch_deg: float = 10.33
    min_range_m: float = 0.50
    max_range_m: float = 15.0
    vertical_fov_min_deg: float = -7.0
    vertical_fov_max_deg: float = 40.0
    num_rings: int = 8
    rays: int = 360
    range_noise_std_m: float = 0.0
    far_dropout_rate: float = 0.0
    azimuth_fov_deg: float = 360.0
    seed: int = 42

    def __post_init__(self):
        if not all(math.isfinite(value) for value in vars(self).values()):
            raise ValueError("LiDAR configuration values must be finite")
        if not all(type(value) is int and value > 0 for value in (self.rays, self.num_rings)):
            raise ValueError("LiDAR rays and num_rings must be positive integers")
        if not 0 <= self.min_range_m < self.max_range_m:
            raise ValueError("LiDAR ranges must satisfy 0 <= min < max")
        if not (0 < self.azimuth_fov_deg <= 360
                and -90 < self.vertical_fov_min_deg <= self.vertical_fov_max_deg < 90):
            raise ValueError("invalid LiDAR field of view")
        if self.range_noise_std_m < 0 or not 0 <= self.far_dropout_rate <= 1:
            raise ValueError("invalid LiDAR noise or dropout")
        if type(self.seed) is not int or self.seed < 0:
            raise ValueError("LiDAR seed must be a nonnegative integer")


def sensor_origin(pose, floor_z, config: LidarConfig):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (float(x + c * config.offset_x_m - s * config.offset_y_m),
            float(y + s * config.offset_x_m + c * config.offset_y_m),
            float(floor_z + BODY_HEIGHT_M + config.offset_z_m))


def _grid_crossings(occupied, origin, direction, resolution, max_range):
    """Find occupied cell entries across grid lines perpendicular to one axis."""
    forward = direction[:, 0] > 0
    parallel = np.abs(direction[:, 0]) < 1e-12
    start = np.floor(origin).astype(int)
    steps = np.arange(1, math.ceil(max_range / resolution) + 2)
    boundary = np.where(forward[:, None], start[0] + steps, start[0] + 1 - steps)
    speed = np.where(parallel, 1.0, direction[:, 0]) / resolution
    distance = (boundary - origin[0]) / speed[:, None]
    ix = boundary - (~forward[:, None])
    # Sample immediately inside the entered cell, including diagonal corner crossings.
    y = origin[1] + (distance + 1e-10) * (direction[:, 1] / resolution)[:, None]
    iy = np.floor(y).astype(int)
    height, width = occupied.shape
    inside = (ix >= 0) & (ix < width) & (iy >= 0) & (iy < height)
    blocked = occupied[iy.clip(0, height - 1), ix.clip(0, width - 1)]
    valid = inside & blocked & ~parallel[:, None] & (distance <= max_range)
    return np.min(np.where(valid, distance, np.inf), axis=1)


def _static_hits(world, xy, direction, max_range):
    origin = (xy - world.origin) / world.resolution
    ix, iy = np.floor(origin).astype(int)
    if 0 <= ix < world.width and 0 <= iy < world.height and world.occupied[iy, ix]:
        return np.zeros(len(direction))
    across_x = _grid_crossings(world.occupied, origin, direction, world.resolution, max_range)
    across_y = _grid_crossings(world.occupied.T, origin[::-1], direction[:, ::-1],
                               world.resolution, max_range)
    return np.minimum(across_x, across_y)


def _obstacle_hits(obstacle, xy, direction, elapsed_s):
    x, y, yaw = obstacle.pose_at(elapsed_s)
    length, width = obstacle.dimensions
    delta = xy - (x, y)
    if obstacle.circular:
        along = -(direction @ delta)
        lateral = direction[:, 0] * delta[1] - direction[:, 1] * delta[0]
        discriminant = (length / 2) ** 2 - lateral ** 2
        half_chord = np.sqrt(np.maximum(discriminant, 0))
        return np.where((discriminant >= 0) & (along + half_chord >= 0),
                        np.maximum(along - half_chord, 0), np.inf)

    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array(((c, -s), (s, c)))
    local_origin = delta @ rotation
    local_direction = direction @ rotation
    half = np.array((length, width)) / 2
    parallel = np.abs(local_direction) < 1e-12
    speed = np.where(parallel, 1.0, local_direction)
    low = (-half - local_origin) / speed
    high = (half - local_origin) / speed
    enter = np.max(np.where(parallel, -np.inf, np.minimum(low, high)), axis=1)
    leave = np.min(np.where(parallel, np.inf, np.maximum(low, high)), axis=1)
    outside = np.any(parallel & (np.abs(local_origin) > half), axis=1)
    enter = np.maximum(enter, 0)
    return np.where((enter <= leave) & ~outside, enter, np.inf)


def _relative_azimuths(config):
    half_fov = math.radians(config.azimuth_fov_deg) / 2
    if config.rays == 1:
        return np.zeros(1)
    if config.azimuth_fov_deg == 360:
        return np.linspace(0, math.tau, config.rays, endpoint=False)
    return np.linspace(-half_fov, half_fov, config.rays)


def simulate_livox_scan(world, pose, elapsed_s, config: LidarConfig, rng=None) -> np.ndarray:
    """Return map-frame XYZ float32 points from the nearest footprint in each azimuth."""
    sx, sy, sz = sensor_origin(pose, world.ground_z(*pose[:2]), config)
    xy = np.array((sx, sy))
    relative = _relative_azimuths(config)
    azimuth = pose[2] + relative
    direction = np.column_stack((np.cos(azimuth), np.sin(azimuth)))
    distance = _static_hits(world, xy, direction, config.max_range_m)
    height = np.full(len(relative), _STATIC_HEIGHT_M)
    for obstacle in world.obstacles:
        if obstacle.present(elapsed_s):
            hit = _obstacle_hits(obstacle, xy, direction, elapsed_s)
            closer = hit < distance
            distance[closer] = hit[closer]
            height[closer] = _OBSTACLE_HEIGHT_M[obstacle.kind]

    # Resolve horizontal occlusion before filtering the blind zone and vertical rings.
    visible = (distance >= config.min_range_m) & (distance <= config.max_range_m)
    distance, direction, height = distance[visible], direction[visible], height[visible]
    surface = xy + distance[:, None] * direction
    ground = world.ground_z(surface[:, 0], surface[:, 1])
    rings = np.radians(np.linspace(config.vertical_fov_min_deg, config.vertical_fov_max_deg,
                                  config.num_rings))
    slope = np.tan(rings - np.radians(config.pitch_deg) * np.cos(relative[visible, None]))
    elevation = sz + distance[:, None] * slope
    # Cap slant range from lidar_link, including after perturbing the returns.
    horizontal_limit = config.max_range_m / np.hypot(1.0, slope)
    ray, ring = np.nonzero((elevation >= ground[:, None] + 0.08)
                          & (elevation <= ground[:, None] + height[:, None])
                          & (distance[:, None] <= horizontal_limit))
    ranges = distance[ray]

    if rng is None and (config.far_dropout_rate or config.range_noise_std_m):
        rng = np.random.default_rng(config.seed)
    if config.far_dropout_rate:
        keep = rng.random(len(ray)) >= config.far_dropout_rate * ranges / config.max_range_m
        ray, ring, ranges = ray[keep], ring[keep], ranges[keep]
    if config.range_noise_std_m:
        ranges = np.clip(ranges + rng.normal(0, config.range_noise_std_m, len(ray)),
                         config.min_range_m, horizontal_limit[ray, ring])
    return np.column_stack((xy + ranges[:, None] * direction[ray],
                            sz + ranges * slope[ray, ring])).astype(np.float32)
