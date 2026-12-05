"""Arbitrate motion on the vehicle with a monotonic lease and command timeout."""
import math
from time import monotonic

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from dddmr_coop_msgs.msg import CoopRoleCommand, MotionState, ProcessStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from std_srvs.srv import SetBool

from .ros_util import RobotNode, SENSOR_QOS, STATE_QOS, changes_time_mode, fresh, spin, stamp_sec


class MotionGuard(RobotNode):
    def __init__(self):
        super().__init__("motion_guard")
        self.lease_timeout = self.declare_parameter("lease_timeout_sec", 0.6).value
        self.command_timeout = self.declare_parameter("command_timeout_sec", 0.35).value
        self.odom_timeout = self.declare_parameter("odom_timeout_sec", 0.5).value
        self.stop_speed = self.declare_parameter("stop_speed", 0.035).value
        if not all(math.isfinite(value) and value > 0 for value in (
                self.lease_timeout, self.command_timeout, self.odom_timeout, self.stop_speed)):
            raise ValueError("invalid motion guard timing or stop threshold")
        self.manual_max_speed = self.declare_parameter("manual_max_speed", 0.5).value
        self.manual_max_yaw = self.declare_parameter("manual_max_yaw_rate", 0.8).value
        if not all(math.isfinite(value) and value > 0
                   for value in (self.manual_max_speed, self.manual_max_yaw)):
            raise ValueError("invalid manual command limits")
        self.authority, self.lease = 0, 0
        self.role = CoopRoleCommand.IDLE
        self.last_role = self.last_stamp = -math.inf
        self.locked = False
        self.quiet_since = None
        self.odom_at = -math.inf
        self.motion = {"nav": (None, -math.inf), "manual": (None, -math.inf)}
        self.goal_active = False
        self.last_cancel = -math.inf
        self.manual_nav = False
        self.manual_goal_deadline = -math.inf
        self.manual_goal_seen = False
        self.exploration_running = False
        self.process_status_at = -math.inf
        self.output = self.create_publisher(Twist, "cmd_vel", 1)
        self.state = self.create_publisher(MotionState, "coop/motion_state", SENSOR_QOS)
        self.create_subscription(CoopRoleCommand, "coop/assist_command", self.receive_role, 5)
        self.create_subscription(Odometry, "odom", self.receive_odom, SENSOR_QOS)
        self.create_subscription(ProcessStatus, "process_agent/status", self.receive_process_status, STATE_QOS)
        self.action_status = self.create_subscription(
            GoalStatusArray, "p2p_move_base/_action/status", self.action, STATE_QOS)
        self.cancel_goal = self.create_client(CancelGoal, "p2p_move_base/_action/cancel_goal")
        self.create_subscription(Twist, "coop/cmd_vel_nav", lambda msg: self.command("nav", msg), SENSOR_QOS)
        self.create_subscription(Twist, "coop/cmd_vel_manual", lambda msg: self.command("manual", msg), SENSOR_QOS)
        self.create_service(SetBool, "coop/manual_navigation", self.set_manual_nav)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=self.steady)
        self.add_on_set_parameters_callback(self.check_time_mode)

    def check_time_mode(self, parameters):
        if changes_time_mode(self, parameters):
            now = monotonic()
            manual, received = self.motion["manual"]
            manual_active = (manual is not None and now - received <= self.command_timeout
                             and bool(manual.linear.x or manual.angular.z))
            if (self.goal_active or self.manual_nav or self.exploration_active(now)
                    or self.can_move(now) and (self.role == CoopRoleCommand.NORMAL_TASK or manual_active)):
                return SetParametersResult(successful=False, reason="请先停止此车的运动指令")
            self.last_role = self.last_stamp = self.odom_at = -math.inf
            self.quiet_since = None
            self.reset_commands()
        return SetParametersResult(successful=True)

    def reset_commands(self):
        for source in self.motion:
            self.motion[source] = (None, -math.inf)

    def receive_role(self, msg):
        if (not msg.authority_id or not fresh(self, msg.stamp, self.lease_timeout)
                or msg.role not in (msg.IDLE, msg.NORMAL_TASK, msg.DEGRADED_STOP)):
            return
        stamp = stamp_sec(msg.stamp)
        if msg.authority_id != self.authority:
            if self.authority or msg.role == CoopRoleCommand.NORMAL_TASK:
                self.locked, self.manual_nav = True, False
            self.authority, self.lease = msg.authority_id, 0
            self.reset_commands()
        elif (stamp < self.last_stamp or msg.lease_id < self.lease
              or (stamp == self.last_stamp and (msg.role, msg.lease_id, bool(msg.recover)) == (self.role, self.lease, False))):
            return
        if msg.role != self.role or msg.lease_id != self.lease:
            self.reset_commands()
            if msg.role != CoopRoleCommand.IDLE:
                self.manual_nav = False
        self.role, self.lease = msg.role, msg.lease_id
        self.last_role, self.last_stamp = monotonic(), stamp
        if msg.role == CoopRoleCommand.DEGRADED_STOP:
            self.locked, self.manual_nav = True, False
        elif (msg.recover and msg.role == CoopRoleCommand.IDLE and self.measured_stop()
              and not self.goal_active):
            self.locked = False

    def receive_odom(self, msg):
        if not fresh(self, msg.header.stamp, self.odom_timeout):
            return
        linear, angular = msg.twist.twist.linear, msg.twist.twist.angular
        if not all(math.isfinite(value) for value in (linear.x, linear.y, angular.z)):
            self.odom_at = -math.inf
            self.quiet_since = None
            self.reset_commands()
            return
        now = monotonic()
        self.odom_at = now
        if (math.hypot(linear.x, linear.y) <= self.stop_speed
                and abs(angular.z) <= self.stop_speed):
            if self.quiet_since is None:
                self.quiet_since = now
        else:
            self.quiet_since = None

    def measured_stop(self):
        now = monotonic()
        return (now - self.odom_at <= self.odom_timeout and self.quiet_since is not None
                and now - self.quiet_since >= 0.25)

    def action(self, msg):
        self.goal_active = any(goal.status in (
            GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
                               for goal in msg.status_list)
        if self.manual_nav and self.goal_active:
            self.manual_goal_seen = True
        if self.manual_goal_seen and not self.goal_active:
            self.manual_nav = self.manual_goal_seen = False
            self.motion["nav"] = (None, -math.inf)

    def set_manual_nav(self, request, response):
        now = monotonic()
        if not request.data:
            self.manual_nav = self.manual_goal_seen = False
            self.motion["nav"] = (None, -math.inf)
            response.success = True
        elif (self.can_move(now) and self.role == CoopRoleCommand.IDLE and self.measured_stop()
              and not self.goal_active and not self.manual_nav):
            self.manual_nav = response.success = True
            self.manual_goal_seen = self.goal_active
            self.manual_goal_deadline = now + 2.0
            self.reset_commands()
        else:
            response.message = "vehicle is not ready for manual navigation"
        return response

    def receive_process_status(self, msg):
        if msg.robot_id != self.robot:
            return
        self.process_status_at = monotonic()
        self.exploration_running = any(
            item.target == "exploration" and item.running for item in msg.targets
        )

    def exploration_active(self, now):
        return self.exploration_running and now - self.process_status_at <= 3.0

    def can_move(self, now):
        return (not self.locked and now - self.last_role <= self.lease_timeout
                and now - self.odom_at <= self.odom_timeout)

    def command(self, source, msg):
        if not all(math.isfinite(value) for value in (msg.linear.x, msg.linear.y, msg.linear.z,
                                                       msg.angular.x, msg.angular.y, msg.angular.z)):
            self.motion[source] = (None, -math.inf)
            return
        if source == "manual":
            previous, previous_at = self.motion["manual"]
            already_manual = (previous is not None and monotonic() - previous_at <= self.command_timeout
                              and bool(previous.linear.x or previous.angular.z))
            if (self.role != CoopRoleCommand.IDLE or self.manual_nav or self.goal_active
                    or not self.measured_stop() and not already_manual):
                return
            msg.linear.x = max(-self.manual_max_speed, min(self.manual_max_speed, msg.linear.x))
            msg.angular.z = max(-self.manual_max_yaw, min(self.manual_max_yaw, msg.angular.z))
            msg.linear.y = msg.linear.z = msg.angular.x = msg.angular.y = 0.0
        self.motion[source] = (msg, monotonic())

    def tick(self):
        now = monotonic()
        if self.goal_active and self.count_publishers("p2p_move_base/_action/status") == 0:
            self.action(GoalStatusArray())
        if (self.last_stamp > -math.inf and not self.locked
                and now - self.last_role > self.lease_timeout):
            self.locked, self.manual_nav = True, False
            self.reset_commands()
        if self.manual_nav and not self.manual_goal_seen and now > self.manual_goal_deadline:
            self.manual_nav = False
        nav = self.can_move(now) and (
            self.role == CoopRoleCommand.NORMAL_TASK
            or self.manual_nav
            or (self.role == CoopRoleCommand.IDLE and self.exploration_active(now))
        )
        manual = (
            self.can_move(now) and self.role == CoopRoleCommand.IDLE
            and not nav and not self.goal_active
        )
        command, received = self.motion["nav" if nav else "manual"]
        available = command is not None and now - received <= self.command_timeout
        if not available or not (nav or manual):
            command = Twist()
        manual_active = manual and available and bool(command.linear.x or command.angular.z)
        self.output.publish(command)
        self.state.publish(MotionState(
            stamp=self.get_clock().now().to_msg(), authority_id=self.authority, lease_id=self.lease,
            locked=self.locked, stopped=self.measured_stop() and not manual_active,
            nav_permitted=nav, manual_active=manual_active))
        if (self.locked and self.goal_active and now - self.last_cancel >= 0.5
                and self.cancel_goal.service_is_ready()):
            self.cancel_goal.call_async(CancelGoal.Request())
            self.last_cancel = now

    def destroy_node(self):
        if self.context.ok():
            self.output.publish(Twist())
        return super().destroy_node()


def main(args=None):
    spin(MotionGuard, args)
