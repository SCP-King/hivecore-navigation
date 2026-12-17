"""Share the simulated joint layout with the live bounded steering model."""
import math


def joint_positions(steering):
    positions = {}
    for leg, angle in zip(("fl", "fr", "rl", "rr"), steering):
        positions[f"{leg}_ankle_yaw"] = float(angle)
        positions[f"{leg}_leg_pitch1"] = math.pi / 4
        positions[f"{leg}_leg_pitch2"] = -5 * math.pi / 12
        positions[f"wheel_{leg}"] = 0.
    return positions


class LiveHull:
    def __init__(self):
        from n01_live_navigation.urdf_projection import RobotProjection
        from .urdf_assets import load_r2_urdf
        self.model = RobotProjection(load_r2_urdf())
        self.key = None

    def __call__(self, steering):
        from n01_live_navigation.robot_footprint import steering_hull, sweep_joints
        # Like RobotFootprintNode, cache after normalizing swept joints.
        joints = sweep_joints(self.model, joint_positions(steering))
        if joints != self.key:
            self.polygon = steering_hull(self.model, joints, max_steer_rad=math.pi / 4)
            self.key = joints
        return self.polygon
