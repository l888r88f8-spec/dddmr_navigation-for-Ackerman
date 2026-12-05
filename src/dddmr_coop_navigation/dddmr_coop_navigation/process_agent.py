"""Supervise an allowlist of local ROS launch targets."""
from collections import deque
from dataclasses import dataclass, field
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
from threading import Lock, Thread
import time

from dddmr_coop_msgs.msg import ProcessStatus, ProcessTargetState
from dddmr_coop_msgs.srv import GetProcessLogs, ProcessControl
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType

from .ros_util import RobotNode, STATE_QOS, changes_time_mode, spin

TARGETS = ("localization", "navigation", "mapping", "exploration", "chassis", "imu", "lidar")
DRIVER_TARGETS = ("chassis", "imu", "lidar")
IDENTIFIER = re.compile(r"[A-Za-z][A-Za-z0-9_]*")
LAUNCH_FILE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*\.(?:py|xml|yaml)")


@dataclass
class Target:
    name: str
    process: object = None
    map_path: str = ""
    planner: str = ""
    exit_code: int = 0
    logs: deque = field(default_factory=lambda: deque(maxlen=500))
    lock: Lock = field(default_factory=Lock)


class ProcessAgent(RobotNode):
    def __init__(self):
        super().__init__("process_agent")
        self.host = socket.gethostname()
        self.map_root = Path(self.declare_parameter("map_root", "~/map").value).expanduser().resolve()
        self.default_map = self.declare_parameter("default_map", "hesai_sim2").value
        self.targets = {name: Target(name) for name in TARGETS}
        self.driver = {}
        for name in DRIVER_TARGETS:
            defaults = ("hunter_base", "hunter_base.launch.py") if (
                name == "chassis" and self.robot == "ackermann") else ("", "")
            package = self.declare_parameter(name + ".package", defaults[0]).value
            launch_file = self.declare_parameter(name + ".launch_file", defaults[1]).value
            args = self.declare_parameter(name + ".args", [""]).value
            if package or launch_file:
                if not IDENTIFIER.fullmatch(package) or not LAUNCH_FILE.fullmatch(launch_file):
                    raise ValueError(f"invalid configured driver for {name}")
                self.driver[name] = (package, launch_file, [arg for arg in args if arg])
        self.status = self.create_publisher(ProcessStatus, "~/status", STATE_QOS)
        self.create_service(ProcessControl, "~/control", self.control)
        self.create_service(GetProcessLogs, "~/get_logs", self.logs)
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0, self.publish_status, clock=self.clock)
        self.add_on_set_parameters_callback(self.check_time_mode)

    def check_time_mode(self, parameters):
        if changes_time_mode(self, parameters) and any(
                self.state(target).running for target in self.targets.values()):
            return SetParametersResult(successful=False, reason="请先停止此车的所有受管进程")
        return SetParametersResult(successful=True)

    def select_map(self, requested, need_ground):
        selection = Path(requested or self.default_map).expanduser()
        path = (self.map_root / selection).resolve(strict=True)
        if not path.is_dir() or not path.is_relative_to(self.map_root):
            raise ValueError("map must be a directory under the configured map root")
        for name in ("GlobalMap.pcd", "GroundMap.pcd") if need_ground else ("GlobalMap.pcd",):
            cloud = (path / name).resolve(strict=True)
            if not cloud.is_relative_to(path) or not cloud.is_file():
                raise ValueError(f"{name} must be a file within the selected map")
        return path

    def command(self, request):
        target = request.target
        robot = self.robot
        use_sim = f"use_sim:={str(request.use_sim).lower()}"
        if target == "localization":
            path = self.select_map(request.map_path, False)
            return ["localizer", "hesai_localization.launch.py", f"robot:={robot}",
                    "use_namespace:=true", f"map_path:={path / 'GlobalMap.pcd'}", use_sim], str(path), ""
        if target == "navigation":
            path = self.select_map(request.map_path, True)
            planner = request.planner or "grid"
            if planner != "grid":
                raise ValueError("cooperative navigation requires the grid planner")
            return ["p2p_move_base", "p2p_move_base_navigation.launch.py", f"robot:={robot}",
                    f"namespace:={robot}", "cooperative:=true", f"planner:={planner}",
                    f"map_path:={path}", use_sim, "use_rviz:=false"], str(path), planner
        if target == "mapping":
            return ["pgo", "hesai_mapping.launch.py", f"robot:={robot}",
                    "use_rviz:=false", use_sim], "", ""
        if target == "exploration":
            return ["p2p_move_base", "p2p_move_base_exploration.launch.py", f"robot:={robot}",
                    "cooperative:=true", "use_rviz:=false", use_sim], "", ""
        if target not in self.driver:
            raise ValueError("driver launch is not configured on this vehicle")
        if request.use_sim:
            raise ValueError("hardware drivers cannot be started in simulation mode")
        package, launch_file, args = self.driver[target]
        if package == "hunter_base" and launch_file == "hunter_base.launch.py":
            args = [arg for arg in args if not arg.startswith("robot:=")] + [f"robot:={robot}"]
        return [package, launch_file, *args], "", ""

    @staticmethod
    def read_lines(target, pipe):
        with pipe:
            for line in iter(pipe.readline, ""):
                with target.lock:
                    target.logs.append(line.rstrip()[-4096:])

    def state(self, target):
        process = target.process
        code = process.poll() if process is not None else None
        running = process is not None and code is None
        if code is not None:
            target.exit_code = code
        detail = "running" if running else "stopped"
        if target.name in DRIVER_TARGETS and target.name not in self.driver:
            detail = "driver not configured"
        return ProcessTargetState(target=target.name, running=running, pid=process.pid if running else 0,
                                  last_exit_code=target.exit_code, active_map_path=target.map_path,
                                  active_planner=target.planner, detail=detail)

    @staticmethod
    def stop_target(target):
        process = target.process
        if process is None:
            target.map_path, target.planner = "", ""
            return
        pgid = process.pid
        for sig, timeout in ((signal.SIGINT, 2.0), (signal.SIGTERM, 0.7), (signal.SIGKILL, 0.4)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + timeout
            group_alive = True
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    try:
                        os.killpg(pgid, 0)
                    except ProcessLookupError:
                        group_alive = False
                        break
                time.sleep(0.05)
            if not group_alive:
                break
        code = process.poll()
        if code is None:
            try:
                code = process.wait(timeout=0.2)
            except subprocess.TimeoutExpired as exc:
                raise RuntimeError("could not stop process group") from exc
        target.exit_code, target.process = code, None
        target.map_path, target.planner = "", ""

    def control(self, request, response):
        target = self.targets.get(request.target)
        if target is None or request.action not in ("start", "stop", "restart"):
            response.message = "invalid action or target"
            return response
        try:
            if request.action in ("start", "restart"):
                if request.use_sim != self.get_parameter("use_sim_time").value:
                    raise ValueError("启动请求的时间模式与车端设置不同，请在 Web 重新应用时间模式")
                if request.action == "start" and self.state(target).running:
                    response.ok, response.message = True, "already running"
                    response.state = self.state(target)
                    return response
                if target.name in ("mapping", "exploration"):
                    if self.state(self.targets["localization"]).running or self.state(self.targets["navigation"]).running:
                        raise ValueError("请先停止定位与导航，再启动建图或探索")
                if target.name == "exploration" and not self.state(self.targets["mapping"]).running:
                    raise ValueError("请先启动建图，再启动自主探索")
                if target.name in ("localization", "navigation"):
                    if self.state(self.targets["mapping"]).running or self.state(self.targets["exploration"]).running:
                        raise ValueError("请先停止建图与探索，再启动定位或导航")
                args, map_path, planner = self.command(request)
            if request.action == "stop" and target.name == "mapping":
                if self.state(self.targets["exploration"]).running:
                    self.stop_target(self.targets["exploration"])
            self.stop_target(target)
            if request.action != "stop":
                process = subprocess.Popen(
                    ["ros2", "launch", *args], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
                    start_new_session=True,
                )
                target.process, target.map_path, target.planner = process, map_path, planner
                Thread(target=self.read_lines, args=(target, process.stdout), daemon=True).start()
            response.ok, response.message = True, f"{request.action} accepted"
        except (OSError, ValueError, RuntimeError) as error:
            response.message = str(error)
        response.state = self.state(target)
        self.publish_status()
        return response

    def logs(self, request, response):
        target = self.targets.get(request.target)
        if target is None:
            response.message = "invalid target"
            return response
        with target.lock:
            response.lines = list(target.logs)[-max(1, min(request.max_lines or 100, 500)):]
        response.ok = True
        return response

    def publish_status(self):
        self.status.publish(ProcessStatus(stamp=self.get_clock().now().to_msg(),
                                          robot_id=self.robot, hostname=self.host,
                                          targets=[self.state(t) for t in self.targets.values()]))

    def destroy_node(self):
        for target in reversed(self.targets.values()):
            try:
                self.stop_target(target)
            except (OSError, RuntimeError) as error:
                self.get_logger().error(f"{target.name}: {error}")
        return super().destroy_node()


def main(args=None):
    spin(ProcessAgent, args)
