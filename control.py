import json
import math
import os
import random
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from scene import TARGETS, PATROL, route, visible, approach_goals

try:
    SPEED = max(0.10, min(0.50, float(os.environ.get("ROBOT_SPEED", "0.40"))))
except ValueError:
    SPEED = 0.40
TURN_SPEED = 1.35


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RoomControl(Node):
    def __init__(self):
        super().__init__("room_control")
        self.pose = self.scan = None
        self.scan_angle = 0.0
        self.odom_time = self.scan_time = 0.0
        self.tasks = []
        self.target = None
        self.state = "idle"
        self.path = []
        self.patrol_index = 0
        self.last_yaw = None
        self.swept = 0.0
        self.sweep_started = None
        self.last_data_warning = 0.0
        self.last_invalid_scan_warning = 0.0
        self.blocked_since = None
        self.replans = 0
        self.vision_search = os.environ.get("ROBOT_SEARCH_MODE") == "vision"
        self.labels = []
        self.labels_time = 0.0
        self.route_failed = False
        self.safe = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status = self.create_publisher(String, "/robot/status", 10)
        self.create_subscription(Odometry, "/sim/pose", self.odom_cb, 10)
        self.create_subscription(LaserScan, "/ultrasonic/scan", self.scan_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(String, "/robot/plan", self.plan_cb, 10)
        self.create_subscription(String, "/camera/objects", self.labels_cb, 10)
        self.create_timer(0.05, self.tick)

    def say(self, text):
        self.get_logger().info(text)
        self.status.publish(String(data=text))

    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.odom_time = time.monotonic()

    def scan_cb(self, msg):
        valid = [(r, i) for i, r in enumerate(msg.ranges) if math.isfinite(r)
                 and msg.range_min <= r <= msg.range_max]
        if valid:
            self.scan, i = min(valid)
            self.scan_angle = msg.angle_min + i * msg.angle_increment
        elif msg.ranges and all(r == math.inf for r in msg.ranges):
            self.scan = msg.range_max
            self.scan_angle = 0.0
        else:
            self.scan = None
            self.scan_angle = 0.0
            now = time.monotonic()
            if now - self.last_invalid_scan_warning > 5:
                self.get_logger().warning(
                    f"Ignoring invalid /ultrasonic/scan ranges (len={len(msg.ranges)})")
                self.last_invalid_scan_warning = now
        self.scan_time = time.monotonic()

    def labels_cb(self, msg):
        try:
            self.labels = json.loads(msg.data)
        except (ValueError, TypeError):
            self.labels = []
        self.labels_time = time.monotonic()

    def found_in_view(self):
        if not visible(self.pose, self.target):
            return False
        if not self.vision_search:
            return True
        coco = {"ball": "sports ball", "plant": "potted plant"}.get(
            self.target, self.target)
        return time.monotonic() - self.labels_time < 3 and coco in self.labels

    def plan_cb(self, msg):
        try:
            tasks = json.loads(msg.data)
            if not isinstance(tasks, list) or len(tasks) > 8 or any(
                t not in (*TARGETS, "random") for t in tasks
            ):
                raise ValueError("Unsupported task")
            self.tasks = tasks
        except (ValueError, TypeError):
            self.tasks = []
        self.target = None
        self.path = []
        self.state = "prepare" if self.tasks else "idle"
        self.blocked_since = None
        self.replans = 0
        self.say("New search plan" if self.tasks else "Stopped")

    def begin_task(self):
        requested = self.tasks[0]
        x, y, _ = self.pose
        if requested == "random":
            far = [name for name, (tx, ty, _, _, _) in TARGETS.items()
                   if math.hypot(tx - x, ty - y) >= 2.2]
            if not far:
                self.tasks = []
                self.state = "idle"
                self.say("No object is at least 2.2 m away.")
                return
            self.target = random.choice(far)
        else:
            self.target = requested
        self.patrol_index = 0
        self.route_failed = False
        self.replans = 0
        self.last_yaw = None
        self.swept = 0.0
        self.sweep_started = None
        self.state = "sweep"
        self.say(f"Searching for {self.target}")

    def follow(self):
        x, y, yaw = self.pose
        while self.path and math.hypot(self.path[0][0] - x, self.path[0][1] - y) < 0.08:
            self.path.pop(0)
        cmd = Twist()
        if not self.path:
            return cmd, True
        px, py = self.path[0]
        error = wrap(math.atan2(py - y, px - x) - yaw)
        cmd.angular.z = max(-TURN_SPEED, min(TURN_SPEED, 2.5 * error))
        if abs(error) < 0.25:
            cmd.linear.x = min(SPEED, 0.9 * math.hypot(px - x, py - y)) * math.cos(error)
        return cmd, False

    def replan(self):
        if self.replans >= 3 or self.state not in ("patrol", "approach"):
            return False
        margin = (0.62, 0.74, 0.86)[self.replans]
        self.replans += 1
        if self.state == "approach":
            goals = approach_goals(self.target, margin)
        else:
            goals = [self.path[-1]] if self.path else []
        new_path = route(self.pose[:2], goals, margin)
        if not new_path:
            return False
        self.path = new_path
        self.say(f"Path blocked at {self.scan:.2f} m. Trying a wider route.")
        return True

    def step(self):
        cmd = Twist()
        x, y, yaw = self.pose
        if self.state == "prepare":
            self.begin_task()
        if self.state in ("sweep", "patrol") and not self.route_failed and self.found_in_view():
            self.path = route((x, y), approach_goals(self.target))
            if self.path:
                self.state = "approach"
                self.say(f"Found {self.target}; approaching")
                return cmd
            self.say(f"{self.target} visible but no route found")
            self.route_failed = True
        if self.state == "sweep":
            if self.sweep_started is None:
                self.sweep_started = time.monotonic()
                self.say("Scanning from current position")
            if self.last_yaw is not None:
                delta = wrap(yaw - self.last_yaw)
                if 0 < delta < 0.3:
                    self.swept += delta
            self.last_yaw = yaw
            # Bound the scan even if pose updates skip angles or turn in
            # the opposite direction. Navigation still requires fresh sensors.
            if self.swept >= math.tau or time.monotonic() - self.sweep_started >= 7:
                self.last_yaw = None
                self.swept = 0.0
                self.sweep_started = None
                while self.patrol_index < len(PATROL):
                    goal = PATROL[self.patrol_index]
                    self.patrol_index += 1
                    self.path = route((x, y), [goal])
                    if self.path:
                        self.state = "patrol"
                        self.say(f"Moving to search waypoint {self.patrol_index}: "
                                 f"({goal[0]:.1f}, {goal[1]:.1f})")
                        break
                else:
                    self.tasks = []
                    self.state = "idle"
                    self.say(f"Search finished without finding {self.target}")
                return cmd
            cmd.angular.z = 1.25
        elif self.state == "patrol":
            cmd, done = self.follow()
            if done:
                self.state = "sweep"
                self.last_yaw = None
                self.sweep_started = None
                self.swept = 0.0
                self.route_failed = False
        elif self.state == "approach":
            cmd, done = self.follow()
            if done:
                self.state = "face"
        elif self.state == "face":
            tx, ty, _, _, _ = TARGETS[self.target]
            error = wrap(math.atan2(ty - y, tx - x) - yaw)
            if abs(error) < 0.12:
                self.say(f"Reached {self.target}")
                self.tasks.pop(0)
                self.state = "prepare" if self.tasks else "idle"
                if not self.tasks:
                    self.say("Plan complete")
            else:
                cmd.angular.z = max(-TURN_SPEED, min(TURN_SPEED, 2.0 * error))
        return cmd

    def tick(self):
        now = time.monotonic()
        odom_fresh = self.pose is not None and now - self.odom_time < 1
        scan_fresh = self.scan is not None and now - self.scan_time < 1
        fresh = odom_fresh and scan_fresh
        cmd = self.step() if fresh and self.state != "idle" else Twist()
        if not fresh:
            self.last_yaw = None
            if self.state != "idle" and now - self.last_data_warning > 5:
                issues = []
                if self.pose is None:
                    issues.append("pose missing")
                elif not odom_fresh:
                    issues.append(f"pose stale ({now - self.odom_time:.2f}s)")
                if self.scan is None:
                    issues.append("scan missing")
                elif not scan_fresh:
                    issues.append(f"scan stale ({now - self.scan_time:.2f}s)")
                self.say("Waiting for fresh simulation data: " + ", ".join(issues))
                self.last_data_warning = now
        if fresh and self.scan < 0.35 and cmd.linear.x > 0:
            cmd = Twist()
            if self.blocked_since is None:
                self.blocked_since = now
            elif now - self.blocked_since > 1:
                if not self.replan():
                    self.tasks = []
                    self.state = "idle"
                    x, y, _ = self.pose
                    self.say(f"Stopped: path blocked at {self.scan:.2f} m "
                             f"at {math.degrees(self.scan_angle):.0f} deg "
                             f"near ({x:.2f}, {y:.2f}). Try another target.")
                self.blocked_since = None
        else:
            self.blocked_since = None
        self.safe.publish(cmd)


def main():
    rclpy.init()
    node = RoomControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.safe.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
