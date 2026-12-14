"""Observe the running navigation stack and submit client goals."""
import json
import math
import time

from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String


class Observer(Node):
    def __init__(self):
        super().__init__("n01_sim_runner_observer")
        self.health = {}
        self.gate = {}
        self.gate_event_mono = None
        self.gate_event = {}
        self.execution = {}
        self.feasibility = {}
        self.world = {}
        self.world_samples = []
        self.status_changes = []
        self.last_occupancy_mono = None
        self.create_subscription(String, "/n01/live_navigation/system_health",
                                 lambda m: self._set("health", m), 10)
        self.create_subscription(String, "/n01/live_navigation/goal_gate_status",
                                 lambda m: self._set("gate", m), 10)
        self.create_subscription(String, "/n01/navigation/execution_status",
                                 lambda m: self._set("execution", m), 10)
        self.create_subscription(String, "/n01/live_navigation/hive2_feasibility",
                                 lambda m: self._set("feasibility", m), 10)
        self.create_subscription(String, "/sim/world_state", self._world, 10)
        self.create_subscription(PointCloud2, "/grid_map/occupancy",
                                 self._occupancy, qos_profile_sensor_data)
        self.goal_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        replay_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.gated_replay_pub = self.create_publisher(
            PoseStamped, "/n01/live_navigation/goal_gated", replay_qos)
        self.enable_pub = self.create_publisher(Bool, "/n01/navigation/enable", 10)
        self.last_goal_msg = None

    def _set(self, field, msg):
        try:
            value = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if field == "gate" and value.get("event") == "goal_evaluated":
            self.gate_event_mono = time.monotonic()
            self.gate_event = value
        previous = getattr(self, field)
        if field in ("gate", "execution", "feasibility") and any(
                previous.get(key) != value.get(key)
                for key in ("state", "reason", "goal_id", "last_goal_accepted")):
            self.status_changes.append({"mono_s": time.monotonic(), "topic": field, "data": value})
        setattr(self, field, value)

    def _world(self, msg):
        self._set("world", msg)
        if self.world:
            self.world_samples.append(self.world.copy())

    def _occupancy(self, _msg):
        self.last_occupancy_mono = time.monotonic()

    def publish_goal(self, goal):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(goal[0])
        msg.pose.position.y = float(goal[1])
        yaw = float(goal[2] if len(goal) > 2 else 0.0)
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.last_goal_msg = msg
        self.enable_pub.publish(Bool(data=True))
        self.goal_pub.publish(msg)
        return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)

    def replay_approved_goal(self):
        if self.last_goal_msg is None:
            raise RuntimeError("no goal available for replay")
        self.gated_replay_pub.publish(self.last_goal_msg)
