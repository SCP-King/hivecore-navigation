"""Accumulate mission motion and serialize the simulated world state."""
import math
import time

from .run_metrics import MotionMetrics


class WorldTelemetry:
    def __init__(self, start_pose):
        self.start_pose = start_pose
        self.started = time.monotonic()
        self.motion = MotionMetrics()
        self.acceleration = 0.0
        self.collision_events = 0
        self.boundary_ticks = 0
        self.last_collision = False
        self.min_clearance = float("inf")
        self.min_dynamic_dist = float("inf")
        self.min_dynamic_clearance = float("inf")
        self.dynamic_interaction_confirmed = False
        self.robot_state = None
        self.elapsed = 0.0

    def record(self, now, dt, pose, speed, yaw_rate, state):
        self.elapsed = now - self.started
        self.robot_state = state
        colliding = state.collision_static or state.collision_dynamic
        new_collision = colliding and not self.last_collision
        self.collision_events += int(new_collision)
        self.last_collision = colliding
        self.boundary_ticks += int(state.out_of_boundary)
        self.min_clearance = min(self.min_clearance, state.min_clearance_m)
        self.min_dynamic_dist = min(self.min_dynamic_dist, state.min_dynamic_dist_m)
        self.min_dynamic_clearance = min(self.min_dynamic_clearance, state.dynamic_clearance_m)
        self.dynamic_interaction_confirmed |= state.triggered_obstacle_nearby
        self.acceleration = self.motion.update_speed(speed, dt)
        self.motion.update_pose(self.start_pose, pose)
        self.motion.update_hold(self.elapsed,
            state.triggered_obstacle_nearby and self.motion.max_speed_mps > 0.02
            and self.collision_events == 0 and self.boundary_ticks == 0, yaw_rate)
        return new_collision

    def snapshot(self, world, pose, yaw_rate, mission_id, scene_path, lidar_config):
        elapsed = self.elapsed
        motion = self.motion
        pose = pose.tolist()
        actors = [item for item in world.snapshot_obstacles(elapsed) if item["active"]]
        for actor in actors:
            actor["floor_z"] = float(world.ground_z(*actor["pose"][:2]))
        return {"schema": "n01.sim_world_state.v2", "elapsed_s": elapsed, "mission_id": mission_id,
            "pose": pose, "floor_z": float(world.ground_z(*pose[:2])),
            "scene_3d_path": scene_path, "lidar_config": lidar_config, "speed_mps": motion.last_speed_mps,
            "yaw_rate_radps": float(yaw_rate),
            "accel_mps2": self.acceleration,
            "min_clearance_m": self.min_clearance if math.isfinite(self.min_clearance) else None,
            "clearance_m": (self.robot_state.min_clearance_m
                            if math.isfinite(self.robot_state.min_clearance_m) else None),
            "max_speed_mps": motion.max_speed_mps, "max_accel_mps2": motion.max_accel_mps2,
            "max_cruise_accel_mps2": motion.max_cruise_accel_mps2,
            "max_brake_decel_mps2": motion.max_brake_decel_mps2,
            "max_displacement_m": motion.max_displacement_m,
            "max_heading_change_deg": motion.max_heading_change_deg,
            "safe_hold_s": motion.safe_hold_s,
            "collision_static": self.robot_state.collision_static,
            "collision_dynamic": self.robot_state.collision_dynamic,
            "collision_count": self.collision_events,
            "out_of_boundary": self.robot_state.out_of_boundary,
            "out_of_boundary_count": self.boundary_ticks,
            "min_dynamic_dist_m": self.min_dynamic_dist if math.isfinite(self.min_dynamic_dist) else None,
            "min_dynamic_clearance_m": (self.min_dynamic_clearance
                                        if math.isfinite(self.min_dynamic_clearance) else None),
            "dynamic_interaction_confirmed": self.dynamic_interaction_confirmed,
            "obstacle_triggers_s": {item.name: item.triggered_at_s for item in world.obstacles
                                    if item.triggered_at_s is not None},
            "dynamic_obstacles": actors}
