"""Fast unit tests for carter_nav.core (no ROS, no simulator). Run on GitHub's hosted runner in seconds.

These use fixed fixture parameters on purpose: they test the LOGIC, not the tuning in nav_params.yaml.
Whether a tuning is safe for the real robot dynamics is what the SIL gate on OSMO decides.
"""
import math
import os
import sys
from dataclasses import replace

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "robot_stack"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sil"))

from carter_nav.core import (  # noqa: E402
    NavParams, Pose2D, PurePursuit, compute_command, densify, front_min_range, ramp, safety_limit,
    stop_distance_for,
)
from geometry import box_polygon, footprint_polygon, polygon_distance  # noqa: E402

P = NavParams(max_linear_vel=0.5, max_angular_vel=1.0, accel_limit=0.5, decel_limit=0.5, lookahead=0.8,
              goal_tolerance=0.15, stop_distance=0.9, safety_half_angle_deg=30.0, footprint_half_width=0.25)


def scan_with_obstacle_at(r: float, n: int = 181, amin: float = -math.radians(135), ainc: float = math.radians(1.5)):
    ranges = [math.inf] * n
    for k in range(n):
        if abs(amin + k * ainc) < math.radians(5):
            ranges[k] = r
    return ranges, amin, ainc


def test_densify_keeps_endpoints_and_spacing():
    pts = densify([(0, 0), (1, 0), (1, 1)], 0.1)
    assert pts[0] == (0, 0) and pts[-1] == (1.0, 1.0)
    assert all(math.dist(a, b) <= 0.1001 for a, b in zip(pts, pts[1:]))


def test_pure_pursuit_straight_line_has_zero_curvature():
    pp = PurePursuit(densify([(0, 0), (10, 0)]))
    k, herr, dgoal = pp.step(Pose2D(0, 0, 0), 0.8)
    assert abs(k) < 1e-6 and abs(herr) < 1e-6 and dgoal == pytest.approx(10.0)


def test_pure_pursuit_steers_toward_path():
    pp = PurePursuit(densify([(0, 0), (10, 0)]))
    k, _, _ = pp.step(Pose2D(0, 0.5, 0), 0.8)      # robot left of the path -> turn right
    assert k < 0


def test_front_min_range_ignores_side_returns():
    ranges, amin, ainc = scan_with_obstacle_at(2.0)
    assert front_min_range(ranges, amin, ainc, P) == pytest.approx(2.0, abs=0.01)
    side = [math.inf] * len(ranges)
    side[0] = 0.3                                    # wall at -135 deg: not in the way
    assert math.isinf(front_min_range(side, amin, ainc, P))


def test_safety_stop_inside_stop_distance():
    assert safety_limit(0.5, P.stop_distance - 0.01, P) == 0.0
    assert safety_limit(0.5, P.slowdown_distance + 1.0, P) == 0.5     # beyond the slow-down zone


def test_ramp_respects_accel_and_decel_limits():
    assert ramp(1.0, 0.0, 0.1, P) == pytest.approx(0.05)
    assert ramp(0.0, 0.5, 0.1, P) == pytest.approx(0.45)


def test_compute_command_stops_for_obstacle():
    pp = PurePursuit(densify([(0, 0), (10, 0)]))
    ranges, amin, ainc = scan_with_obstacle_at(0.5)
    cmd = compute_command(Pose2D(0, 0, 0), pp, ranges, amin, ainc, v_prev=0.5, dt=0.05, p=P)
    assert cmd.mode == "safety_stop" and cmd.v < 0.5


def test_compute_command_goal_reached_is_zero():
    pp = PurePursuit(densify([(0, 0), (1, 0)]))
    cmd = compute_command(Pose2D(0.95, 0, 0), pp, None, 0, 0, v_prev=0.0, dt=0.05, p=P)
    assert (cmd.v, cmd.w, cmd.mode) == (0.0, 0.0, "goal")


def test_braking_from_cruise_stops_before_obstacle_with_fixture_params():
    """Closed-loop kinematic check at the FIXTURE speed (0.5 m/s): the logic brakes in time."""
    pp = PurePursuit(densify([(0, 0), (20, 0)]))
    x, v, dt, obstacle_x = 0.0, 0.0, 0.05, 6.0
    for _ in range(400):
        ranges, amin, ainc = scan_with_obstacle_at(obstacle_x - x)
        cmd = compute_command(Pose2D(x, 0, 0), pp, ranges, amin, ainc, v, dt, P)
        v = cmd.v
        x += v * dt
    assert v == 0.0 and x < obstacle_x


def test_clearance_geometry():
    fp = {"x_min": -0.5, "x_max": 0.2, "y_min": -0.25, "y_max": 0.25}
    box = box_polygon((2.0, 0.0), (1.0, 1.0))        # front face at x=1.5
    assert polygon_distance(footprint_polygon(0, 0, 0, fp), box) == pytest.approx(1.3)
    assert polygon_distance(footprint_polygon(1.4, 0, 0, fp), box) == 0.0


# ---- PERF-142: speed-aware stopping --------------------------------------------------------------
def test_stop_distance_grows_with_speed():
    assert stop_distance_for(0.0, P) == P.stop_distance
    assert stop_distance_for(1.0, P) == pytest.approx(1.0 ** 2 / (2 * P.decel_limit) + P.stop_margin)
    assert stop_distance_for(1.2, P) > stop_distance_for(1.0, P)


def test_slowdown_zone_caps_speed_before_the_stop_zone():
    fast = replace(P, max_linear_vel=1.0)
    v = safety_limit(1.0, 2.0, fast, v_prev=1.0)
    assert fast.approach_vel < v < 1.0
    assert safety_limit(1.0, 5.0, fast, v_prev=1.0) == 1.0          # far away: no effect


def _closed_loop_stop(params, obstacle_x=8.0, scan_period=0.1, dt=0.05):
    """Kinematic closed loop with a 10 Hz scan (detection latency), like the real robot."""
    pp = PurePursuit(densify([(0, 0), (20, 0)]))
    x, v, t, last_scan, rng = 0.0, 0.0, 0.0, -1.0, None
    for _ in range(1000):
        if t - last_scan >= scan_period:
            rng, last_scan = scan_with_obstacle_at(obstacle_x - x), t
        cmd = compute_command(Pose2D(x, 0, 0), pp, rng[0], rng[1], rng[2], v, dt, params)
        v = cmd.v
        x += v * dt
        t += dt
    return x, v


def test_braking_at_1mps_stops_before_obstacle():
    """The PERF-142 regression, now pinned at unit level: at 1.0 m/s the robot still stops with margin."""
    x, v = _closed_loop_stop(replace(P, max_linear_vel=1.0))
    assert v == 0.0
    assert 8.0 - x >= 0.5                                               # lidar-to-obstacle gap at rest
