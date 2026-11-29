"""carter_nav ROS 2 node: /<robot>/goal_path + /<robot>/odom + /<robot>/scan -> /<robot>/cmd_vel.

One process drives every robot listed in the `robots` parameter. The control loop is a timer on SIM time
(use_sim_time:=true), so behaviour depends on simulated seconds, not on how fast the pod's CPU is.
"""
from __future__ import annotations

import json
import math
import os
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from carter_nav.core import NavParams, Pose2D, PurePursuit, compute_command, densify  # noqa: E402

PARAM_NAMES = [
    "max_linear_vel", "max_angular_vel", "accel_limit", "decel_limit", "lookahead", "goal_tolerance",
    "stop_distance", "safety_half_angle_deg", "footprint_half_width", "resume_margin",
    "stop_margin", "slowdown_distance", "approach_vel",
]


class RobotController:
    def __init__(self, node: Node, name: str, params: NavParams):
        self.node, self.name, self.p = node, name, params
        self.pose: Pose2D | None = None
        self.scan: LaserScan | None = None
        self.pp: PurePursuit | None = None
        self.v_prev = 0.0
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Odometry, f"/{name}/odom", self.on_odom, 20)
        node.create_subscription(LaserScan, f"/{name}/scan", self.on_scan, 10)
        node.create_subscription(Path, f"/{name}/goal_path", self.on_path, latched)
        self.cmd_pub = node.create_publisher(Twist, f"/{name}/cmd_vel", 10)
        self.state_pub = node.create_publisher(String, f"/{name}/nav_state", 10)

    def on_odom(self, m: Odometry) -> None:
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = Pose2D(m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def on_scan(self, m: LaserScan) -> None:
        self.scan = m

    def on_path(self, m: Path) -> None:
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]
        self.pp = PurePursuit(densify(pts, 0.1)) if len(pts) >= 2 else None
        self.node.get_logger().info(f"[{self.name}] new path: {len(pts)} waypoints, frame={m.header.frame_id}")

    def tick(self, dt: float) -> None:
        if self.pose is None:
            return
        ranges = list(self.scan.ranges) if self.scan else None
        amin = self.scan.angle_min if self.scan else 0.0
        ainc = self.scan.angle_increment if self.scan else 0.0
        cmd = compute_command(self.pose, self.pp, ranges, amin, ainc, self.v_prev, dt, self.p)
        self.v_prev = cmd.v
        t = Twist()
        t.linear.x, t.angular.z = cmd.v, cmd.w
        self.cmd_pub.publish(t)
        self.state_pub.publish(String(data=json.dumps(
            {"mode": cmd.mode, "v": round(cmd.v, 3), "w": round(cmd.w, 3),
             "min_range": None if math.isinf(cmd.min_range) else round(cmd.min_range, 3)})))


class CarterNav(Node):
    def __init__(self):
        super().__init__("carter_nav")
        self.declare_parameter("robots", ["carter"])
        self.declare_parameter("control_rate_hz", 20.0)
        defaults = NavParams()
        values = {}
        for n in PARAM_NAMES:
            default = getattr(defaults, n, 0.0)
            default = float(default) if not isinstance(default, bool) else default
            self.declare_parameter(n, default)
            values[n] = self.get_parameter(n).value
        self.params = NavParams.from_dict(values)
        rate = float(self.get_parameter("control_rate_hz").value)
        self.dt = 1.0 / rate
        self.robots = [RobotController(self, r, self.params) for r in self.get_parameter("robots").value]
        self.create_timer(self.dt, self.tick)          # sim-time timer when use_sim_time:=true
        self.get_logger().info(f"carter_nav up: robots={[r.name for r in self.robots]} params={self.params}")

    def tick(self) -> None:
        for r in self.robots:
            r.tick(self.dt)


def main() -> None:
    rclpy.init()
    node = CarterNav()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
