import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from .mission import ROBOTS

SENSOR_QOS = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
STATE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def changes_time_mode(node, parameters):
    return any(parameter.name == "use_sim_time" and parameter.type_ == Parameter.Type.BOOL
               and parameter.value != node.get_parameter("use_sim_time").value
               for parameter in parameters)


def fresh(node, stamp, timeout, future=0.15):
    if stamp.sec < 0 or stamp.nanosec >= 1_000_000_000:
        return False
    source = stamp_sec(stamp)
    age = node.get_clock().now().nanoseconds * 1e-9 - source
    return source > 0 and -future <= age <= timeout


def yaw_of(q):
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-8:
        raise ValueError("invalid orientation")
    x, y, z, w = (q.x / norm, q.y / norm, q.z / norm, q.w / norm)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def pose_valid(pose):
    try:
        yaw_of(pose.orientation)
    except ValueError:
        return False
    p = pose.position
    return all(math.isfinite(value) for value in (p.x, p.y, p.z))


class RobotNode(Node):
    def __init__(self, name):
        super().__init__(name)
        self.robot = self.declare_parameter("robot", self.get_namespace().strip("/")).value
        if self.robot not in ROBOTS or self.get_namespace() != "/" + self.robot:
            raise ValueError("launch under /diff_drive or /ackermann")


def spin(factory, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
