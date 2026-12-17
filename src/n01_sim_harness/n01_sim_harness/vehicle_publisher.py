"""Publish the simulated vehicle pose, localization, joints, and TF."""
import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from .sim_sensors import body_transforms, bridge_status, odometry


class VehiclePublisher:
    CHASSIS_PARAMETERS = {
        "chassis.wheel_radius": 0.095,
        "chassis.wheel_base_x": 0.56,
        "chassis.wheel_base_y": 0.27,
        "chassis.delta_y": 0.085,
        "chassis.max_linear_speed": 2.0,
        "chassis.spin_v_threshold": 0.01,
        "chassis.steer.yaw_soft_limit_rad": math.pi,
        "chassis.steer.near_zero_bias": 1.0,
        "chassis.steer.max_speed": 1.57,
        "chassis.drive.max_speed": 20.0,
        "chassis.omega_per_linear": 1.25,
    }

    def __init__(self, node):
        self.body_pub = node.create_publisher(Odometry, "/body_pose", qos_profile_sensor_data)
        self.odom_pub = node.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self.localization_pub = node.create_publisher(
            Odometry, "/n01/localization/pose", qos_profile_sensor_data)
        self.localization_status_pub = node.create_publisher(
            DiagnosticArray, "/n01/localization/status", qos_profile_sensor_data)
        self.joint_pub = node.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        self.bridge_pub = node.create_publisher(String, "/n01/live_navigation/readiness", 10)
        self.tf = TransformBroadcaster(node)
        node.create_service(GetParameters, "/chassis_controller/get_parameters",
                            self.on_chassis_parameters)

    def on_chassis_parameters(self, request, response):
        """Expose the simulated plant's verified Hive2 geometry contract."""
        response.values = [ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE,
            double_value=float(self.CHASSIS_PARAMETERS[name]))
            for name in request.names]
        return response

    def publish(self, stamp, pose, localized, ground_z, steering, twist, steer_rates=None, drive_rates=None):
        floor = ground_z(*pose[:2])
        localized_body = odometry(stamp, localized, "map", ground_z(*localized[:2]),
                                  twist, world_velocity=True)
        self.body_pub.publish(localized_body)
        self.localization_pub.publish(localized_body)
        body = odometry(stamp, pose, "odom", floor, twist)
        self.odom_pub.publish(body)

        joints = JointState()
        joints.header.stamp = stamp
        for i, (leg, angle) in enumerate(zip(("fl", "fr", "rl", "rr"), steering)):
            joints.name.extend((f"{leg}_ankle_yaw", f"{leg}_leg_pitch1", f"{leg}_leg_pitch2", f"wheel_{leg}"))
            joints.position.extend((float(angle), math.pi / 4.0, -5.0 * math.pi / 12.0, 0.0))
            joints.velocity.extend((float(steer_rates[i]) if steer_rates is not None else 0.,
                                    0., 0., float(drive_rates[i]) if drive_rates is not None else 0.))
        self.joint_pub.publish(joints)

        status = DiagnosticArray()
        status.header.stamp = stamp
        diag = DiagnosticStatus(level=DiagnosticStatus.OK, name="localization", message="tracking_ready")
        diag.values = [KeyValue(key="map_loaded", value="true"),
                       KeyValue(key="session", value="tracking"),
                       KeyValue(key="reloc_ok", value="true"),
                       KeyValue(key="reloc_fitness", value="0.0"),
                       KeyValue(key="imu_sync_ok", value="true")]
        status.status = [diag]
        self.localization_status_pub.publish(status)

        self.tf.sendTransform(body_transforms(body))
        self.bridge_pub.publish(bridge_status(stamp, localized, body))
