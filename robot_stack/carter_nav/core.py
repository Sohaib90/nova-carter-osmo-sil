"""carter_nav core: path following + safety stop for a differential-drive AMR. Pure Python, no ROS.

Everything the robot decides lives here so it can be unit-tested in milliseconds (tests/unit) and then
exercised in closed loop against physics on OSMO (tests/sil). node.py is only ROS plumbing.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields


@dataclass
class NavParams:
    max_linear_vel: float = 0.6      # m/s   cruise speed
    max_angular_vel: float = 1.0     # rad/s
    accel_limit: float = 0.5         # m/s^2 how fast the controller ramps speed up
    decel_limit: float = 0.5         # m/s^2 how hard the controller brakes
    lookahead: float = 0.8           # m     pure-pursuit lookahead distance
    goal_tolerance: float = 0.15     # m
    stop_distance: float = 0.9       # m     lidar range at which the robot commands a stop
    safety_half_angle_deg: float = 30.0   # front cone checked for obstacles
    footprint_half_width: float = 0.25    # m, used to ignore returns that cannot hit the robot
    resume_margin: float = 0.15      # m     hysteresis: once stopped, resume only beyond stop_distance + this
    stop_margin: float = 0.35        # m     extra distance on top of the braking distance v^2/(2*decel)
    slowdown_distance: float = 2.5   # m     start slowing down when an obstacle is closer than this
    approach_vel: float = 0.4        # m/s   speed when entering the stop zone

    @classmethod
    def from_dict(cls, d: dict) -> "NavParams":
        names = {f.name for f in fields(cls)}
        return cls(**{k: float(v) for k, v in d.items() if k in names})


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def densify(waypoints: list[tuple[float, float]], step: float = 0.1) -> list[tuple[float, float]]:
    pts = [tuple(waypoints[0])]
    for (x0, y0), (x1, y1) in zip(waypoints, waypoints[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        pts += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(1, n + 1)]
    return pts


class PurePursuit:
    """Classic pure pursuit on a densified polyline. Progress index only moves forward."""

    def __init__(self, path: list[tuple[float, float]]):
        self.path = path
        self.idx = 0

    def closest(self, pose: Pose2D, window: int = 60) -> tuple[int, float]:
        best, best_d = self.idx, math.inf
        for i in range(self.idx, min(len(self.path), self.idx + window)):
            d = math.hypot(self.path[i][0] - pose.x, self.path[i][1] - pose.y)
            if d < best_d:
                best, best_d = i, d
        self.idx = best
        return best, best_d

    def step(self, pose: Pose2D, lookahead: float) -> tuple[float, float, float]:
        """Returns (curvature, heading_error, distance_to_goal)."""
        i, _ = self.closest(pose)
        target = self.path[-1]
        for j in range(i, len(self.path)):
            if math.hypot(self.path[j][0] - pose.x, self.path[j][1] - pose.y) >= lookahead:
                target = self.path[j]
                break
        dx, dy = target[0] - pose.x, target[1] - pose.y
        # target in robot frame
        lx = math.cos(-pose.yaw) * dx - math.sin(-pose.yaw) * dy
        ly = math.sin(-pose.yaw) * dx + math.cos(-pose.yaw) * dy
        l2 = max(lx * lx + ly * ly, 1e-6)
        curvature = 2.0 * ly / l2
        heading_err = math.atan2(ly, lx)
        gx, gy = self.path[-1]
        return curvature, heading_err, math.hypot(gx - pose.x, gy - pose.y)


def front_min_range(ranges: list[float], angle_min: float, angle_inc: float, p: NavParams) -> float:
    """Closest return inside the front safety cone that lies within the robot's swept width."""
    half = math.radians(p.safety_half_angle_deg)
    best = math.inf
    for k, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        a = angle_min + k * angle_inc
        if abs(a) <= half and abs(r * math.sin(a)) <= p.footprint_half_width + 0.1:
            best = min(best, r * math.cos(a))
    return best


def stop_distance_for(v: float, p: NavParams) -> float:
    """Distance needed to stop from speed v with the controller's braking (decel_limit), plus a margin.

    A fixed stop distance is only safe up to the speed it was tuned for: braking distance grows with v^2.
    Never below the configured stop_distance.
    """
    return max(p.stop_distance, v * v / (2.0 * p.decel_limit) + p.stop_margin)


def safety_limit(v_desired: float, min_range: float, p: NavParams, v_prev: float = 0.0) -> float:
    """Speed allowed by the safety layer given the closest obstacle ahead."""
    d_stop = stop_distance_for(v_prev, p)
    threshold = d_stop + (p.resume_margin if v_prev < 0.05 else 0.0)            # hysteresis when stopped
    if min_range < threshold:
        return 0.0
    if p.slowdown_distance > d_stop and min_range < p.slowdown_distance:          # slow-down zone
        frac = (min_range - d_stop) / (p.slowdown_distance - d_stop)
        v_desired = min(v_desired, p.approach_vel + (p.max_linear_vel - p.approach_vel) * frac)
    return v_desired


def ramp(v_target: float, v_prev: float, dt: float, p: NavParams) -> float:
    """Limit acceleration and braking to what the controller is allowed to command."""
    if v_target > v_prev:
        return min(v_target, v_prev + p.accel_limit * dt)
    return max(v_target, v_prev - p.decel_limit * dt)


@dataclass
class Command:
    v: float
    w: float
    mode: str          # "follow" | "safety_stop" | "rotate" | "goal" | "idle"
    min_range: float


def compute_command(pose: Pose2D, pp: PurePursuit | None, ranges: list[float] | None,
                    angle_min: float, angle_inc: float, v_prev: float, dt: float, p: NavParams) -> Command:
    if pp is None:
        return Command(0.0, 0.0, "idle", math.inf)
    min_r = front_min_range(ranges, angle_min, angle_inc, p) if ranges else math.inf
    kappa, herr, dgoal = pp.step(pose, p.lookahead)
    if dgoal < p.goal_tolerance:
        return Command(0.0, 0.0, "goal", min_r)
    if abs(herr) > math.radians(60):                    # face the path first
        w = max(-p.max_angular_vel, min(p.max_angular_vel, 1.5 * herr))
        return Command(ramp(0.0, v_prev, dt, p), w, "rotate", min_r)
    v = p.max_linear_vel
    if abs(kappa) > 1e-3:
        v = min(v, p.max_angular_vel / abs(kappa))      # don't exceed max yaw rate in curves
    v = min(v, math.sqrt(2.0 * p.decel_limit * max(dgoal - p.goal_tolerance, 0.0)))  # arrive smoothly
    v_safe = safety_limit(v, min_r, p, v_prev)
    mode = "follow" if v_safe >= v - 1e-9 else ("safety_stop" if v_safe == 0.0 else "slowdown")
    v_cmd = ramp(v_safe, v_prev, dt, p)
    w = max(-p.max_angular_vel, min(p.max_angular_vel, kappa * v_cmd))
    return Command(v_cmd, w, mode, min_r)
