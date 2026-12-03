"""Mission task selection, independent of ROS transport."""

from dataclasses import dataclass, field
import math

ROBOTS = ("diff_drive", "ackermann")
PENDING, ACTIVE, COMPLETED, REASSIGNED, FAILED, CANCELED = range(6)


@dataclass
class Task:
    id: int
    x: float
    y: float
    yaw: float = 0.0
    preferred: str = "auto"
    z: float = 0.0
    status: int = PENDING
    assigned: str = ""
    failed: set[str] = field(default_factory=set)
    note: str = ""
    waiting_for_stop: bool = False


@dataclass
class Robot:
    name: str
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    online: bool = False
    healthy: bool = False
    locked: bool = False
    pose_valid: bool = True


class Mission:
    def __init__(self):
        self.tasks: list[Task] = []
        self.robots = {name: Robot(name) for name in ROBOTS}
        self.running = False

    @staticmethod
    def eligible(robot):
        return robot.online and robot.healthy and not robot.locked and robot.pose_valid

    def choose(self, name):
        robot = self.robots[name]
        if not self.running or not self.eligible(robot):
            return None
        if any(task.status == ACTIVE and task.assigned == name for task in self.tasks):
            return None

        def priority(task):
            distance = math.hypot(robot.x - task.x, robot.y - task.y)
            heading = math.atan2(task.y - robot.y, task.x - robot.x)
            initial = abs(math.remainder(heading - robot.yaw, 2 * math.pi))
            final = abs(math.remainder(task.yaw - heading, 2 * math.pi))
            bias = 0.0
            if name == "ackermann":
                bias = 0.35 * (initial + final) / (1.0 + distance)
            return task.preferred != name, distance + bias, task.id

        candidates = (
            task for task in self.tasks
            if task.status in (PENDING, REASSIGNED)
            and not task.waiting_for_stop and name not in task.failed
            and (task.preferred in ("auto", name) or self.robots[task.preferred].locked)
        )
        return min(candidates, key=priority, default=None)

    def fail(self, task, robot_name):
        task.failed.add(robot_name)
        task.assigned = ""
        eligible_peer = any(
            name != robot_name and name not in task.failed and self.eligible(robot)
            for name, robot in self.robots.items()
        )
        task.status = REASSIGNED if task.preferred == "auto" and eligible_peer else FAILED
        task.note = "goal rejected or aborted by " + robot_name

    def reassign_pinned(self, name):
        for task in self.tasks:
            if task.preferred == name and task.status in (PENDING, REASSIGNED):
                task.status = REASSIGNED
                task.note = "preferred vehicle unavailable"
