#!/usr/bin/env python3
"""Exploration bridge between tare_planner and p2p_move_base.

Provides:
1. A lightweight ``/get_plan`` action server (``dddmr_sys_core/action/GetPlan``)
   that turns TARE's local path or straight robot->goal segment into a dense
   3-D ``nav_msgs/Path``, avoiding a redundant global perception/planner stack.
2. A ``/p2p_move_base`` action client that forwards debounced ``/way_point``
   targets from ``tare_planner`` to ``p2p_move_base``.
"""

import math
import threading
import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

import tf2_ros

from dddmr_sys_core.action import GetPlan, PToPMoveBase
from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool


def yaw_to_quaternion(yaw: float) -> Quaternion:
    half = 0.5 * yaw
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(half)
    q.w = math.cos(half)
    return q


def quaternion_to_yaw(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def dist_2d(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def dist_3d(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


class TareToP2PBridge(Node):
    def __init__(self) -> None:
        super().__init__('tare_to_p2p_bridge')

        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_base_frame', 'diff_drive/mapping_base_link')
        self.declare_parameter('way_point_topic', '/way_point')
        self.declare_parameter('local_path_topic', '/local_path')
        self.declare_parameter('odom_topic', '/pgo/base_odom')
        self.declare_parameter('exploration_finish_topic', '/exploration_finish')
        self.declare_parameter('route_action_name', 'get_plan')
        self.declare_parameter('p2p_action_name', 'p2p_move_base')
        self.declare_parameter('min_goal_change_m', 0.6)
        self.declare_parameter('min_goal_interval_sec', 1.0)
        self.declare_parameter('path_sample_step_m', 0.20)
        self.declare_parameter('local_path_max_age_sec', 3.0)
        self.declare_parameter('local_path_match_radius_m', 2.5)

        self._global_frame = str(self.get_parameter('global_frame').value)
        self._robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self._min_goal_change_m = max(
            0.1, float(self.get_parameter('min_goal_change_m').value))
        self._min_goal_interval_sec = max(
            0.1, float(self.get_parameter('min_goal_interval_sec').value))
        self._path_sample_step_m = max(
            0.05, float(self.get_parameter('path_sample_step_m').value))
        self._local_path_max_age_sec = max(
            0.2, float(self.get_parameter('local_path_max_age_sec').value))
        self._local_path_match_radius_m = max(
            0.5, float(self.get_parameter('local_path_match_radius_m').value))

        way_point_topic = str(self.get_parameter('way_point_topic').value)
        local_path_topic = str(self.get_parameter('local_path_topic').value)
        odom_topic = str(self.get_parameter('odom_topic').value)
        finish_topic = str(self.get_parameter('exploration_finish_topic').value)
        route_action_name = str(self.get_parameter('route_action_name').value)
        p2p_action_name = str(self.get_parameter('p2p_action_name').value)

        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._odom_pose: Optional[Tuple[float, float, float, float]] = None
        self._local_path_pts: List[Tuple[float, float, float]] = []
        self._local_path_mono: float = 0.0
        self._latest_waypoint: Optional[Tuple[float, float, float]] = None
        self._latest_waypoint_mono: float = 0.0
        self._exploration_finished = False

        self._last_sent_goal: Optional[Tuple[float, float, float]] = None
        self._last_sent_mono: float = 0.0
        self._goal_active = False
        self._goal_seq = 0

        self.create_subscription(
            PointStamped,
            way_point_topic,
            self._on_waypoint,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Path,
            local_path_topic,
            self._on_local_path,
            5,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Odometry,
            odom_topic,
            self._on_odom,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Bool,
            finish_topic,
            self._on_exploration_finish,
            5,
            callback_group=self._cb_group,
        )

        self._get_plan_server = ActionServer(
            self,
            GetPlan,
            route_action_name,
            execute_callback=self._execute_get_plan,
            goal_callback=self._handle_get_plan_goal,
            cancel_callback=self._handle_get_plan_cancel,
            callback_group=self._cb_group,
        )
        self._p2p_client = ActionClient(
            self,
            PToPMoveBase,
            p2p_action_name,
            callback_group=self._cb_group,
        )

        self._dispatch_timer = self.create_timer(
            0.2, self._on_dispatch_timer, callback_group=self._cb_group)

        self.get_logger().info(
            'tare_to_p2p_bridge ready: way_point=%s local_path=%s odom=%s '
            'get_plan=%s p2p=%s min_change=%.2f m min_interval=%.2f s' % (
                way_point_topic, local_path_topic, odom_topic,
                route_action_name, p2p_action_name,
                self._min_goal_change_m, self._min_goal_interval_sec))

    def _current_robot_pose(self) -> Optional[Tuple[float, float, float, float]]:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._global_frame, self._robot_base_frame, rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            if all(math.isfinite(v) for v in (t.x, t.y, t.z, q.x, q.y, q.z, q.w)):
                return (t.x, t.y, t.z, quaternion_to_yaw(q))
        except Exception:  # pylint: disable=broad-except
            pass
        with self._lock:
            return self._odom_pose

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        with self._lock:
            self._odom_pose = (p.x, p.y, p.z, quaternion_to_yaw(q))

    def _on_local_path(self, msg: Path) -> None:
        pts: List[Tuple[float, float, float]] = []
        for pose in msg.poses:
            p = pose.pose.position
            if math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z):
                pts.append((p.x, p.y, p.z))
        if len(pts) >= 2:
            with self._lock:
                self._local_path_pts = pts
                self._local_path_mono = time.monotonic()

    def _on_waypoint(self, msg: PointStamped) -> None:
        p = msg.point
        if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
            return
        with self._lock:
            self._latest_waypoint = (p.x, p.y, p.z)
            self._latest_waypoint_mono = time.monotonic()

    def _on_exploration_finish(self, msg: Bool) -> None:
        with self._lock:
            was_finished = self._exploration_finished
            self._exploration_finished = bool(msg.data)
        if msg.data and not was_finished:
            self.get_logger().info('TARE reported exploration finished.')

    def _handle_get_plan_goal(self, _goal_request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _handle_get_plan_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _interpolate_polyline(
        self, waypoints: List[Tuple[float, float, float]]
    ) -> List[Tuple[float, float, float]]:
        if not waypoints:
            return []
        dense: List[Tuple[float, float, float]] = [waypoints[0]]
        for idx in range(1, len(waypoints)):
            prev = dense[-1]
            curr = waypoints[idx]
            seg_len = dist_3d(prev, curr)
            if seg_len < 1e-4:
                continue
            steps = max(1, int(math.ceil(seg_len / self._path_sample_step_m)))
            for s in range(1, steps + 1):
                alpha = float(s) / float(steps)
                dense.append((
                    prev[0] + alpha * (curr[0] - prev[0]),
                    prev[1] + alpha * (curr[1] - prev[1]),
                    prev[2] + alpha * (curr[2] - prev[2]),
                ))
        if len(dense) == 1:
            dense.append(waypoints[-1])
        return dense

    def _extract_tare_segment(
        self,
        start_xyz: Tuple[float, float, float],
        goal_xyz: Tuple[float, float, float],
    ) -> Optional[List[Tuple[float, float, float]]]:
        with self._lock:
            if (not self._local_path_pts or
                    time.monotonic() - self._local_path_mono > self._local_path_max_age_sec):
                return None
            pts = list(self._local_path_pts)

        if len(pts) < 2:
            return None

        start_idx = min(range(len(pts)), key=lambda i: dist_2d(pts[i], start_xyz))
        goal_idx = min(range(len(pts)), key=lambda i: dist_2d(pts[i], goal_xyz))
        if (dist_2d(pts[start_idx], start_xyz) > self._local_path_match_radius_m or
                dist_2d(pts[goal_idx], goal_xyz) > self._local_path_match_radius_m):
            return None
        if goal_idx < start_idx:
            return None

        segment: List[Tuple[float, float, float]] = [start_xyz]
        for pt in pts[start_idx:goal_idx + 1]:
            if dist_3d(segment[-1], pt) >= 0.05:
                segment.append(pt)
        if dist_3d(segment[-1], goal_xyz) >= 0.05:
            segment.append(goal_xyz)
        elif len(segment) == 1:
            segment.append(goal_xyz)
        return segment

    def _build_nav_path(
        self,
        start_xyz: Tuple[float, float, float],
        goal_xyz: Tuple[float, float, float],
        fallback_yaw: float,
    ) -> Path:
        raw_pts = self._extract_tare_segment(start_xyz, goal_xyz)
        if raw_pts is None:
            raw_pts = [start_xyz, goal_xyz]
        dense_pts = self._interpolate_polyline(raw_pts)

        path = Path()
        now_msg = self.get_clock().now().to_msg()
        path.header.frame_id = self._global_frame
        path.header.stamp = now_msg

        n = len(dense_pts)
        for i, pt in enumerate(dense_pts):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = pt[0]
            pose.pose.position.y = pt[1]
            pose.pose.position.z = pt[2]
            yaw = fallback_yaw
            if n >= 2:
                if i + 1 < n:
                    dx = dense_pts[i + 1][0] - pt[0]
                    dy = dense_pts[i + 1][1] - pt[1]
                else:
                    dx = pt[0] - dense_pts[i - 1][0]
                    dy = pt[1] - dense_pts[i - 1][1]
                if math.hypot(dx, dy) > 1e-4:
                    yaw = math.atan2(dy, dx)
            pose.pose.orientation = yaw_to_quaternion(yaw)
            path.poses.append(pose)
        return path

    def _execute_get_plan(self, goal_handle) -> GetPlan.Result:
        t_start = time.monotonic()
        request = goal_handle.request
        result = GetPlan.Result()

        if not request.activate_threading:
            goal_handle.succeed()
            return result

        robot_pose = self._current_robot_pose()
        if request.start.header.frame_id:
            sp = request.start.pose.position
            start_xyz = (sp.x, sp.y, sp.z)
            fallback_yaw = quaternion_to_yaw(request.start.pose.orientation)
        elif robot_pose is not None:
            start_xyz = (robot_pose[0], robot_pose[1], robot_pose[2])
            fallback_yaw = robot_pose[3]
        else:
            self.get_logger().warning(
                'get_plan aborted: no start pose and no TF/odom available.')
            goal_handle.abort()
            return result

        gp = request.goal.pose.position
        goal_xyz = (gp.x, gp.y, gp.z)
        result.path = self._build_nav_path(start_xyz, goal_xyz, fallback_yaw)

        elapsed = time.monotonic() - t_start
        sec = int(elapsed)
        nanosec = int((elapsed - sec) * 1e9)
        result.planning_time.sec = sec
        result.planning_time.nanosec = nanosec

        goal_handle.succeed()
        return result

    def _on_dispatch_timer(self) -> None:
        if not self._p2p_client.server_is_ready():
            return
        robot_pose = self._current_robot_pose()
        if robot_pose is None:
            return

        with self._lock:
            waypoint = self._latest_waypoint
            finished = self._exploration_finished
            goal_active = self._goal_active
            last_goal = self._last_sent_goal
            last_sent_mono = self._last_sent_mono

        if waypoint is None:
            return

        robot_xyz = (robot_pose[0], robot_pose[1], robot_pose[2])
        if finished and dist_2d(robot_xyz, waypoint) < 0.5:
            return

        now = time.monotonic()
        if goal_active:
            if last_goal is not None and dist_2d(waypoint, last_goal) < self._min_goal_change_m:
                return
            if now - last_sent_mono < self._min_goal_interval_sec:
                return
        else:
            if now - last_sent_mono < 0.5:
                return
            if finished and last_goal is not None and dist_2d(waypoint, last_goal) < 0.35:
                return

        dx = waypoint[0] - robot_pose[0]
        dy = waypoint[1] - robot_pose[1]
        yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.1 else robot_pose[3]

        goal_msg = PToPMoveBase.Goal()
        goal_msg.target_pose.header.frame_id = self._global_frame
        goal_msg.target_pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.target_pose.pose.position.x = waypoint[0]
        goal_msg.target_pose.pose.position.y = waypoint[1]
        goal_msg.target_pose.pose.position.z = waypoint[2]
        goal_msg.target_pose.pose.orientation = yaw_to_quaternion(yaw)

        with self._lock:
            self._goal_seq += 1
            seq = self._goal_seq
            self._last_sent_goal = waypoint
            self._last_sent_mono = now
            self._goal_active = True

        self.get_logger().info(
            'Sending exploration goal #%d: (%.2f, %.2f, %.2f)' % (
                seq, waypoint[0], waypoint[1], waypoint[2]))
        future = self._p2p_client.send_goal_async(goal_msg)
        future.add_done_callback(lambda f, s=seq: self._on_p2p_goal_response(f, s))

    def _on_p2p_goal_response(self, future, seq: int) -> None:
        try:
            handle = future.result()
        except Exception as error:  # pylint: disable=broad-except
            self.get_logger().warning('P2P goal #%d send failed: %s' % (seq, error))
            with self._lock:
                if seq == self._goal_seq:
                    self._goal_active = False
            return

        if not handle.accepted:
            self.get_logger().warning('P2P goal #%d rejected.' % seq)
            with self._lock:
                if seq == self._goal_seq:
                    self._goal_active = False
            return

        result_future = handle.get_result_async()
        result_future.add_done_callback(lambda f, s=seq: self._on_p2p_result(f, s))

    def _on_p2p_result(self, future, seq: int) -> None:
        status = None
        try:
            wrapped = future.result()
            status = wrapped.status
        except Exception as error:  # pylint: disable=broad-except
            self.get_logger().warning('P2P goal #%d result error: %s' % (seq, error))

        with self._lock:
            if seq == self._goal_seq:
                self._goal_active = False
        self.get_logger().debug('P2P goal #%d finished (status=%s).' % (seq, status))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TareToP2PBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
