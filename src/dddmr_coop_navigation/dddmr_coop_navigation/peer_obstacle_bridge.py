"""Broadcast a sparse, time-validated cuboid around each peer."""
import math

from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .mission import ROBOTS
from .ros_util import SENSOR_QOS, fresh, spin, stamp_sec


def surface(bounds, inflation):
    if (len(bounds) != 6 or not math.isfinite(inflation) or inflation < 0
            or any(not math.isfinite(value) for value in bounds)
            or any(bounds[i] >= bounds[i + 1] for i in (0, 2, 4))):
        raise ValueError("invalid peer cuboid")
    axes = []
    for lo, hi in zip(bounds[::2], bounds[1::2]):
        lo, hi = lo - inflation, hi + inflation
        axes.append([lo + index * (hi - lo) / 3 for index in range(4)])
    return [(x, y, z) for i, x in enumerate(axes[0]) for j, y in enumerate(axes[1])
            for k, z in enumerate(axes[2]) if any(index in (0, 3) for index in (i, j, k))]


def transform_points(points, t):
    q = t.rotation
    magnitude = math.hypot(q.x, q.y, q.z, q.w)
    p = t.translation
    if magnitude < 1e-8 or not all(math.isfinite(v) for v in (magnitude, p.x, p.y, p.z)):
        return []
    x, y, z, w = (q.x/magnitude, q.y/magnitude, q.z/magnitude, q.w/magnitude)
    transformed = []
    for a, b, c in points:
        u, v, s = 2 * (y*c - z*b), 2 * (z*a - x*c), 2 * (x*b - y*a)
        transformed.append((p.x + a + w*u + y*s - z*v,
                            p.y + b + w*v + z*u - x*s,
                            p.z + c + w*s + x*v - y*u))
    return transformed


class PeerObstacleBridge(Node):
    def __init__(self):
        super().__init__("peer_obstacle_bridge")
        self.timeout = self.declare_parameter("peer_pose_timeout_sec", 0.45).value
        self.skew = self.declare_parameter("clock_skew_warn_sec", 0.15).value
        inflation = self.declare_parameter("safety_inflation_m", 0.15).value
        if not all(math.isfinite(value) and value > 0 for value in (self.timeout, self.skew)):
            raise ValueError("invalid peer timing parameters")
        defaults = {
            "ackermann": [-0.38, 0.50, -0.32, 0.32, -0.10, 0.55],
            "diff_drive": [-0.39, 0.39, -0.25, 0.25, -0.10, 0.55],
        }
        self.shells = {
            name: surface(self.declare_parameter(name + ".cuboid", defaults[name]).value, inflation)
            for name in ROBOTS
        }
        self.cloud_publishers = {name: self.create_publisher(
            PointCloud2, "/" + name + "/coop/external_obstacles", SENSOR_QOS) for name in ROBOTS}
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.available = None
        self.create_timer(0.1, self.tick)

    def tick(self):
        transforms = {}
        for name in ROBOTS:
            try:
                transform = self.tf.lookup_transform("map", name + "/base_link", Time())
                if fresh(self, transform.header.stamp, self.timeout, self.skew):
                    transforms[name] = transform
            except TransformException:
                pass
        skewed = (len(transforms) == 2 and abs(
            stamp_sec(transforms[ROBOTS[0]].header.stamp) -
            stamp_sec(transforms[ROBOTS[1]].header.stamp)) > self.skew)
        ready = len(transforms) > 0 and not skewed
        if ready != self.available:
            if not ready:
                self.get_logger().warning("peer obstacles incomplete or skewed across vehicles")
            self.available = ready
        for target, peer in (ROBOTS, ROBOTS[::-1]):
            header = Header(frame_id="map", stamp=self.get_clock().now().to_msg())
            points = []
            if peer in transforms:
                header.stamp = transforms[peer].header.stamp
                points = transform_points(self.shells[peer], transforms[peer].transform)
            self.cloud_publishers[target].publish(create_cloud_xyz32(header, points))


def main(args=None):
    spin(PeerObstacleBridge, args)
