"""Schedule a shared mission while tracking outstanding goals and vehicle stops."""
from dataclasses import dataclass
import math
import secrets
from time import monotonic

from action_msgs.msg import GoalStatus
from dddmr_coop_msgs.msg import (
    CoopRoleCommand, MissionState, MissionTask, MotionState, MppiSafetyScale,
    RobotHealthStatus, RobotSummary,
)
from dddmr_coop_msgs.srv import MissionControl, SetMission
from dddmr_sys_core.action import PToPMoveBase
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .mission import ACTIVE, CANCELED, COMPLETED, FAILED, PENDING, REASSIGNED, ROBOTS, Mission, Task
from .ros_util import SENSOR_QOS, STATE_QOS, changes_time_mode, fresh, pose_valid, spin, stamp_sec, yaw_of


@dataclass
class Vehicle:
    odom: object = None
    health: object = None
    motion: object = None
    motion_at: float = -math.inf
    pose: object = None
    lease: int = 0
    recover: bool = False
    seen: bool = False
    handshook: bool = False


@dataclass
class Flight:
    task: Task
    started: float
    handle: object = None
    disposition: str = ""
    disposition_at: float = 0.0
    terminal: bool = False
    cancel_at: float = -math.inf


class Coordinator(Node):
    def __init__(self):
        super().__init__("coop_mission_coordinator")
        self.timeout = self.declare_parameter("comms_timeout_sec", 3.0).value
        self.skew_warn = self.declare_parameter("clock_skew_warn_sec", 0.15).value
        if not all(math.isfinite(x) and x > 0 for x in (self.timeout, self.skew_warn)):
            raise ValueError("invalid mission timing parameters")
        self.force_stop = self.declare_parameter("publish_force_stop", True).value
        self.authority = secrets.randbits(63) + 1
        self.mission = Mission()
        self.status = MissionState.IDLE
        self.vehicles = {name: Vehicle() for name in ROBOTS}
        self.flights = {}
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.action_clients, self.roles, self.scales = {}, {}, {}
        for name, vehicle in self.vehicles.items():
            prefix = "/" + name
            self.action_clients[name] = ActionClient(self, PToPMoveBase, prefix + "/p2p_move_base")
            self.roles[name] = self.create_publisher(CoopRoleCommand, prefix + "/coop/assist_command", 5)
            self.scales[name] = self.create_publisher(MppiSafetyScale, prefix + "/coop/mppi_safety_scale", 5)
            self.create_subscription(Odometry, prefix + "/localization/odometry",
                                     lambda msg, v=vehicle: setattr(v, "odom", msg), SENSOR_QOS)
            self.create_subscription(RobotHealthStatus, prefix + "/coop/health_status",
                                     lambda msg, n=name: self.health(n, msg), SENSOR_QOS)
            self.create_subscription(MotionState, prefix + "/coop/motion_state",
                                     lambda msg, v=vehicle: self.motion(v, msg), SENSOR_QOS)
        self.publisher = self.create_publisher(MissionState, "/coop/mission_state", STATE_QOS)
        self.create_service(SetMission, "/coop/mission/set_tasks", self.set_tasks)
        self.create_service(SetMission, "/coop/mission/append_tasks",
                            lambda request, response: self.set_tasks(request, response, append=True))
        self.create_service(MissionControl, "/coop/mission/control", self.control)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.tick, clock=self.steady)
        self.last_state, self.last_publish, self.last_warning = None, -math.inf, -math.inf
        self.add_on_set_parameters_callback(self.check_time_mode)

    def check_time_mode(self, parameters):
        if changes_time_mode(self, parameters):
            if self.mission.running or self.flights:
                return SetParametersResult(successful=False, reason="请先停止协同任务和活动导航目标")
            for vehicle in self.vehicles.values():
                vehicle.odom = vehicle.health = vehicle.motion = vehicle.pose = None
                vehicle.motion_at = -math.inf
                vehicle.seen = False
            self.last_state = None
        return SetParametersResult(successful=True)

    def health(self, name, msg):
        if msg.robot_id == name:
            self.vehicles[name].health = msg

    def motion(self, vehicle, msg):
        if msg.authority_id == self.authority and fresh(self, msg.stamp, self.timeout):
            vehicle.motion, vehicle.motion_at = msg, monotonic()

    @staticmethod
    def reply(response, ok, message):
        response.ok, response.message = ok, message
        return response

    def set_status(self, status):
        self.status = status
        self.mission.running = status == MissionState.RUNNING

    def set_tasks(self, request, response, *, append=False):
        if self.mission.running or self.flights:
            return self.reply(response, False, "pause or cancel and wait for current goals to stop")
        keep_existing = append and self.status in (MissionState.IDLE, MissionState.PAUSED)
        previous = self.mission.tasks if keep_existing else []
        if not request.tasks or len(previous) + len(request.tasks) > 500:
            return self.reply(response, False, "provide between 1 and 500 tasks")
        tasks = []
        ids = {task.id for task in previous}
        for item in request.tasks:
            pose = item.target_pose.pose
            preferred = item.preferred_robot or "auto"
            if (not item.task_id or item.task_id in ids or item.target_pose.header.frame_id != "map"
                    or preferred not in ("auto", *ROBOTS) or not pose_valid(pose)):
                return self.reply(response, False, "each task needs a unique ID and valid map pose")
            ids.add(item.task_id)
            p = pose.position
            tasks.append(Task(item.task_id, p.x, p.y, yaw_of(pose.orientation), preferred, p.z))
        self.mission.tasks = previous + tasks
        if request.auto_start:
            self.set_status(MissionState.RUNNING)
        elif not keep_existing:
            self.set_status(MissionState.IDLE)
        self.publish_state(True)
        if append:
            return self.reply(response, True, f"协同任务共有 {len(self.mission.tasks)} 个航点")
        return self.reply(response, True, "mission accepted")

    def control(self, request, response):
        command, name = request.command, request.target_robot
        if command in (request.START, request.RESUME):
            expected = MissionState.IDLE if command == request.START else MissionState.PAUSED
            if self.status != expected or not self.mission.tasks or self.flights:
                return self.reply(response, False, "mission unavailable or vehicles still stopping")
            self.set_status(MissionState.RUNNING)
        elif command in (request.PAUSE, request.CANCEL):
            pause = command == request.PAUSE
            if pause and not self.mission.running:
                return self.reply(response, False, "mission is not running")
            self.set_status(MissionState.PAUSED if pause else MissionState.CANCELED)
            for flight in self.flights.values():
                if not pause or not flight.disposition:
                    new_disposition = "pause" if pause else "cancel"
                    if flight.disposition != new_disposition:
                        flight.disposition_at = monotonic()
                    flight.disposition = new_disposition
            if not pause:
                for task in self.mission.tasks:
                    if task.status in (PENDING, REASSIGNED):
                        task.status = CANCELED
        elif command == request.CLEAR:
            if self.flights:
                return self.reply(response, False, "wait for current goals to stop")
            self.mission.tasks.clear()
            self.set_status(MissionState.IDLE)
            for vehicle in ROBOTS:
                self.try_recover(vehicle)
        elif command == request.TRIGGER_TAKEOVER and name in self.vehicles:
            self.fault(name)
        elif command == request.RECOVER_ROBOT and name in self.vehicles:
            if not self.try_recover(name):
                return self.reply(response, False, "vehicle must be healthy and confirmed stopped")
        else:
            return self.reply(response, False, "invalid command or vehicle")
        self.publish_roles()
        self.publish_state(True)
        return self.reply(response, True, "command accepted")

    def stopped(self, name):
        vehicle = self.vehicles[name]
        state = vehicle.motion
        return (state is not None and monotonic() - vehicle.motion_at < self.timeout
                and state.lease_id == vehicle.lease and state.stopped and not state.nav_permitted)

    def try_recover(self, name):
        robot = self.mission.robots[name]
        health = self.external_health(self.vehicles[name])
        health_ok = health is None or health.health_state in (health.HEALTHY, health.CAMERA_LOST)
        if not health_ok or not self.stopped(name) or name in self.flights:
            return False
        self.vehicles[name].recover = True
        return True

    def fault(self, name):
        self.mission.robots[name].locked = True
        self.vehicles[name].recover = False
        self.vehicles[name].handshook = True
        flight = self.flights.get(name)
        if flight is not None and flight.disposition != "cancel":
            if flight.disposition != "takeover":
                flight.disposition_at = monotonic()
            flight.disposition = "takeover"
            flight.task.waiting_for_stop = True
            flight.task.note = "waiting for the previous vehicle to stop"
        self.mission.reassign_pinned(name)

    def read_pose(self, name, vehicle):
        try:
            tf = self.tf.lookup_transform("map", name + "/base_link", Time())
            if fresh(self, tf.header.stamp, self.timeout):
                pose = PoseStamped(header=tf.header)
                p = tf.transform.translation
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p.x, p.y, p.z
                pose.pose.orientation = tf.transform.rotation
                return pose
        except TransformException:
            pass
        odom = vehicle.odom
        if (odom is not None and odom.header.frame_id == "map"
                and odom.child_frame_id == name + "/base_link"
                and fresh(self, odom.header.stamp, self.timeout)):
            return PoseStamped(header=odom.header, pose=odom.pose.pose)
        return None

    def external_health(self, vehicle):
        return vehicle.health if vehicle.health and fresh(self, vehicle.health.stamp, self.timeout) else None

    def update(self, name):
        robot, vehicle = self.mission.robots[name], self.vehicles[name]
        pose = self.read_pose(name, vehicle)
        robot.pose_valid = pose is not None and pose_valid(pose.pose)
        vehicle.pose = pose if robot.pose_valid else None
        if robot.pose_valid:
            robot.x, robot.y = pose.pose.position.x, pose.pose.position.y
            robot.yaw = yaw_of(pose.pose.orientation)
        health = self.external_health(vehicle)
        robot.online = robot.pose_valid or (health is not None and health.health_state != health.COMMS_LOST)
        robot.healthy = robot.online and (health is None or health.health_state in (
            health.HEALTHY, health.CAMERA_LOST))
        vehicle.seen = vehicle.seen or robot.online
        lease_ok = vehicle.motion is not None and monotonic() - vehicle.motion_at < self.timeout
        if lease_ok and not vehicle.motion.locked:
            vehicle.handshook = True
            if vehicle.recover:
                robot.locked, vehicle.recover = False, False
        # Auto-recover an idle stationary board whose motion_guard locked solely due to
        # a coordinator restart generating a new authority_id (never bypasses real faults).
        startup_authority_lock = (
            not vehicle.handshook and not robot.locked and name not in self.flights
            and lease_ok and vehicle.motion.locked
        )
        if startup_authority_lock:
            if (vehicle.motion.stopped and not vehicle.motion.nav_permitted
                    and not vehicle.motion.manual_active
                    and (health is None or health.health_state in (health.HEALTHY, health.CAMERA_LOST))):
                vehicle.recover = True
            return
        if (name in self.flights and (not robot.healthy or not robot.pose_valid or not lease_ok
                                     or not self.action_clients[name].server_is_ready())
                or not robot.locked and (vehicle.seen and not robot.online
                                           or lease_ok and vehicle.motion.locked)):
            self.fault(name)

    def dispatch(self, name, task):
        goal = PToPMoveBase.Goal(target_pose=self.target_pose(task))
        future = self.action_clients[name].send_goal_async(goal)
        flight = Flight(task, monotonic())
        task.status, task.assigned, task.note = ACTIVE, name, ""
        self.vehicles[name].lease += 1
        self.flights[name] = flight
        future.add_done_callback(lambda reply: self.accepted(name, flight, reply))

    def accepted(self, name, flight, future):
        try:
            flight.handle = future.result()
            if flight.handle.accepted:
                if self.flights.get(name) is not flight:
                    flight.handle.cancel_goal_async()
                    return
                flight.handle.get_result_async().add_done_callback(
                    lambda reply: self.result(name, flight, reply))
                return
        except Exception as error:
            self.get_logger().error(f"{name} action goal response failed: {error}")
            self.fault(name)
            return
        self.finish(name, flight, GoalStatus.STATUS_ABORTED)

    def result(self, name, flight, future):
        try:
            self.finish(name, flight, future.result().status)
        except Exception as error:
            self.get_logger().error(f"{name} action result failed: {error}")
            self.fault(name)

    def finish(self, name, flight, status):
        if self.flights.get(name) is not flight:
            return
        flight.terminal = True
        if status == GoalStatus.STATUS_SUCCEEDED:
            flight.task.status = COMPLETED
            flight.task.waiting_for_stop = False
            flight.task.note = ""
            self.flights.pop(name, None)
            return
        if not flight.disposition:
            self.mission.fail(flight.task, name)
            self.flights.pop(name, None)

    def settle(self, name, flight):
        now = monotonic()
        if not flight.disposition and flight.handle is None and now - flight.started > self.timeout:
            self.fault(name)
        if not flight.disposition:
            return
        if not flight.terminal and flight.handle is not None and now - flight.cancel_at > 0.5:
            flight.handle.cancel_goal_async()
            flight.cancel_at = now
        vehicle = self.vehicles[name]
        robot = self.mission.robots[name]
        motion_fresh = vehicle.motion is not None and (now - vehicle.motion_at) < self.timeout
        grace_expired = flight.disposition_at > 0.0 and (now - flight.disposition_at) >= max(2.0, self.timeout * 2.0)
        unresponsive = (not robot.online) or (not motion_fresh) or grace_expired
        if flight.disposition == "takeover":
            safe_locked = self.stopped(name) and vehicle.motion.locked and robot.pose_valid
            if not safe_locked and not unresponsive:
                return
            if not safe_locked:
                robot.locked = True
        else:
            clean_stop = self.stopped(name) and (flight.terminal or (flight.handle is None and now - flight.started > self.timeout))
            if not clean_stop and not unresponsive:
                return
        task = flight.task
        task.assigned, task.waiting_for_stop, task.note = "", False, flight.disposition
        task.status = {"pause": PENDING, "cancel": CANCELED, "takeover": REASSIGNED}[flight.disposition]
        if flight.disposition == "takeover":
            task.failed.add(name)
        self.flights.pop(name, None)

    def target_pose(self, task):
        target = PoseStamped()
        target.header.frame_id = "map"
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x, target.pose.position.y, target.pose.position.z = task.x, task.y, task.z
        target.pose.orientation.z = math.sin(task.yaw / 2)
        target.pose.orientation.w = math.cos(task.yaw / 2)
        return target

    def role(self, name):
        if self.mission.robots[name].locked and not self.vehicles[name].recover:
            return CoopRoleCommand.DEGRADED_STOP
        flight = self.flights.get(name)
        return CoopRoleCommand.NORMAL_TASK if flight and not flight.disposition else CoopRoleCommand.IDLE

    def publish_roles(self):
        stamp = self.get_clock().now().to_msg()
        for name, vehicle in self.vehicles.items():
            role = self.role(name)
            self.roles[name].publish(CoopRoleCommand(
                stamp=stamp, role=role, peer_robot_id=next(peer for peer in ROBOTS if peer != name),
                authority_id=self.authority, lease_id=vehicle.lease, recover=vehicle.recover))
            if self.force_stop:
                self.scales[name].publish(MppiSafetyScale(
                    stamp=stamp, force_stop=role == CoopRoleCommand.DEGRADED_STOP))

    def publish_state(self, force=False):
        now = monotonic()
        signature = (self.status, tuple(
            (task.id, task.status, task.assigned, task.note) for task in self.mission.tasks),
            tuple((robot.online, robot.locked, robot.healthy) for robot in self.mission.robots.values()))
        if not force and signature == self.last_state and now - self.last_publish < 1:
            return
        state = MissionState(stamp=self.get_clock().now().to_msg(), mission_status=self.status)
        newest = max((stamp_sec(v.pose.header.stamp) for v in self.vehicles.values() if v.pose), default=0.0)
        for name, robot in self.mission.robots.items():
            vehicle = self.vehicles[name]
            health = self.external_health(vehicle)
            skew = newest - stamp_sec(vehicle.pose.header.stamp) if vehicle.pose else 0.0
            summary = RobotSummary(
                robot_id=name, online=robot.online, pose_valid=robot.pose_valid, role=self.role(name),
                health_state=(health.health_state if health else
                              RobotHealthStatus.HEALTHY if robot.online else RobotHealthStatus.COMMS_LOST),
                confidence=health.confidence if health else float(robot.healthy),
                clock_skew_sec=health.clock_skew_sec if health else skew,
                active_task_id=self.flights[name].task.id if name in self.flights else 0,
                completed_count=sum(task.status == COMPLETED and task.assigned == name
                                    for task in self.mission.tasks))
            if vehicle.pose:
                summary.pose = vehicle.pose
            state.vehicles.append(summary)
            if abs(summary.clock_skew_sec) > self.skew_warn and now - self.last_warning >= 5:
                self.get_logger().warning(f"{name} localization timestamp lag is {summary.clock_skew_sec:.3f} s")
                self.last_warning = now
        state.tasks = [
            MissionTask(task_id=t.id, target_pose=self.target_pose(t), preferred_robot=t.preferred,
                        assigned_robot=t.assigned, status=t.status, failed_robots=sorted(t.failed), note=t.note)
            for t in self.mission.tasks
        ]
        self.publisher.publish(state)
        self.last_state, self.last_publish = signature, now

    def tick(self):
        for name in ROBOTS:
            self.update(name)
        for name, flight in tuple(self.flights.items()):
            self.settle(name, flight)
        if self.mission.running:
            for name in ROBOTS:
                task = self.mission.choose(name)
                if (task is not None and name not in self.flights and self.stopped(name)
                        and self.action_clients[name].server_is_ready()):
                    try:
                        self.dispatch(name, task)
                    except Exception as error:
                        self.get_logger().error(f"{name} could not send goal: {error}")
            if (not self.flights and self.mission.tasks
                    and all(t.status in (COMPLETED, FAILED, CANCELED) for t in self.mission.tasks)):
                self.set_status(MissionState.COMPLETED if all(t.status == COMPLETED for t in self.mission.tasks)
                                else MissionState.FAILED)
        self.publish_roles()
        self.publish_state()


def main(args=None):
    spin(Coordinator, args)
