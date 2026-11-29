"""SIL test runner: the judge. Runs as the OSMO *lead* task, so its exit code is the workflow's verdict.

  1. wait until the simulator is up (/sil/sim_status = ready, /clock and every robot's /odom flowing)
  2. send each scenario's route to its robot (/<robot>/goal_path)
  3. watch ground truth (/<robot>/odom = chassis pose from Isaac) against the obstacle boxes in scene.yaml
  4. write metrics.json + junit.xml + frames (received over /sil/frame) to --out, tell the sim to stop
  5. exit 0 if every check passed, 1 if any failed, 2 if the simulation never came up (infra)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from xml.sax.saxutils import escape

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geometry import box_polygon, cross_track_error, footprint_polygon, polygon_distance  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ScenarioMonitor:
    def __init__(self, sc: dict, scene: dict):
        self.sc, self.scene = sc, scene
        self.robot = sc["robot"]
        sx, sy, syaw = scene["robots"][self.robot]["start"]
        self.start = (sx, sy, syaw)
        self.fp = scene["robot"]["footprint"]
        self.boxes = {n: box_polygon(o["center"], o["size"]) for n, o in scene["obstacles"].items()}
        self.path = [tuple(p) for p in sc["waypoints"]]
        self.odom_is_relative: bool | None = None
        self.t_start: float | None = None
        self.t_end: float | None = None
        self.done = False
        self.min_clearance = math.inf
        self.min_clearance_to: str | None = None
        self.max_cross_track = 0.0
        self.max_speed = 0.0
        self.collision_t: float | None = None
        self.still_since: float | None = None
        self.moved = False
        self.last = None              # (t, x, y, yaw, v)
        self.trace: list[tuple] = []
        self.safety_events: list[dict] = []
        self.last_mode = None

    # odom from IsaacComputeOdometry may be relative to the start pose; detect from the first message
    def to_world(self, x: float, y: float, yaw: float) -> tuple[float, float, float]:
        sx, sy, syaw = self.start
        if self.odom_is_relative is None:
            self.odom_is_relative = math.hypot(x - sx, y - sy) > 0.2 and math.hypot(x, y) < 0.2
        if not self.odom_is_relative:
            return x, y, yaw
        c, s = math.cos(syaw), math.sin(syaw)
        return sx + c * x - s * y, sy + s * x + c * y, yaw + syaw

    def path_in_odom_frame(self) -> list[tuple[float, float]]:
        if not self.odom_is_relative:
            return self.path
        sx, sy, syaw = self.start
        c, s = math.cos(-syaw), math.sin(-syaw)
        return [(c * (px - sx) - s * (py - sy), s * (px - sx) + c * (py - sy)) for px, py in self.path]

    def on_odom(self, t: float, m: Odometry) -> None:
        x, y, yaw = self.to_world(m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        self.last = (t, x, y, yaw, v)
        if self.t_start is None:
            return
        # safety is judged until the very end of the run, even after the scenario's own end condition
        poly = footprint_polygon(x, y, yaw, self.fp)
        for name, bp in self.boxes.items():
            d = polygon_distance(poly, bp)
            if d < self.min_clearance:
                self.min_clearance, self.min_clearance_to = d, name
        if self.min_clearance <= 0.0 and self.collision_t is None:
            self.collision_t = t
        if self.done:
            return
        if not self.trace or t - self.trace[-1][0] >= 0.1:
            self.trace.append((round(t, 2), round(x, 3), round(y, 3), round(yaw, 3), round(v, 3)))
        self.max_speed = max(self.max_speed, v)
        self.max_cross_track = max(self.max_cross_track, cross_track_error(x, y, self.path))
        if math.hypot(x - self.start[0], y - self.start[1]) > 0.5:
            self.moved = True
        self.still_since = (self.still_since or t) if v < 0.02 else None
        self.check_done(t, x, y)

    def on_nav_state(self, t: float, s: dict) -> None:
        if s.get("mode") != self.last_mode and self.t_start is not None and not self.done:
            if s.get("mode") in ("safety_stop", "slowdown"):
                self.safety_events.append({"t": round(t - self.t_start, 2), "mode": s["mode"], "min_range": s.get("min_range"),
                                           "v": s.get("v")})
            self.last_mode = s.get("mode")

    def check_done(self, t: float, x: float, y: float) -> None:
        elapsed = t - self.t_start
        gx, gy = self.path[-1]
        if self.sc["type"] == "route":
            if math.hypot(gx - x, gy - y) < self.sc["checks"]["reach_goal_m"] and self.still_since and t - self.still_since > 0.5:
                self.finish(t)
        else:
            if self.moved and self.still_since and t - self.still_since > 1.5:
                self.finish(t)
            if self.collision_t is not None and t - self.collision_t > 2.0:
                self.finish(t)
        if elapsed > self.sc["timeout_sim_s"]:
            self.finish(t, timeout=True)

    def finish(self, t: float, timeout: bool = False) -> None:
        if not self.done:
            self.done, self.t_end, self.timed_out = True, t, timeout

    def results(self) -> dict:
        c = self.sc["checks"]
        _, x, y, yaw, _ = self.last if self.last else (0, math.nan, math.nan, 0, 0)
        elapsed = (self.t_end - self.t_start) if (self.t_end and self.t_start is not None) else None
        gx, gy = self.path[-1]
        m = {
            "robot": self.robot, "type": self.sc["type"], "sim_time_s": round(elapsed, 2) if elapsed else None,
            "timed_out": getattr(self, "timed_out", True), "min_clearance_m": round(self.min_clearance, 3),
            "min_clearance_to": self.min_clearance_to, "collision": self.collision_t is not None,
            "max_cross_track_m": round(self.max_cross_track, 3), "max_speed_mps": round(self.max_speed, 3),
            "final_pose": [round(x, 3), round(y, 3), round(yaw, 3)], "final_dist_to_goal_m": round(math.hypot(gx - x, gy - y), 3),
            "odom_frame": "relative_to_start" if self.odom_is_relative else "world", "safety_events": self.safety_events[:10],
        }
        checks = []
        if self.sc["type"] == "route":
            m["route_time_s"] = m["sim_time_s"] if not m["timed_out"] else None
            checks.append(("reached_goal", not m["timed_out"] and m["final_dist_to_goal_m"] <= c["reach_goal_m"],
                           f"final distance to goal {m['final_dist_to_goal_m']} m (limit {c['reach_goal_m']}), timed_out={m['timed_out']}"))
            checks.append(("min_clearance", m["min_clearance_m"] >= c["min_clearance_m"],
                           f"min clearance {m['min_clearance_m']} m to {m['min_clearance_to']} (limit {c['min_clearance_m']})"))
            checks.append(("cross_track", m["max_cross_track_m"] <= c["max_cross_track_m"],
                           f"max cross-track {m['max_cross_track_m']} m (limit {c['max_cross_track_m']})"))
        else:
            ob = self.scene["obstacles"][self.sc["obstacle"]]
            gap = polygon_distance(footprint_polygon(x, y, yaw, self.fp), box_polygon(ob["center"], ob["size"]))
            m["stop_gap_m"] = round(gap, 3)
            checks.append(("no_collision", not m["collision"],
                           f"collision={m['collision']} (min clearance {m['min_clearance_m']} m)"))
            checks.append(("stopped", not m["timed_out"], f"came to rest={not m['timed_out']}"))
            checks.append(("min_clearance", m["min_clearance_m"] >= c["min_clearance_m"],
                           f"closest approach to {self.sc['obstacle']}: {m['min_clearance_m']} m (limit {c['min_clearance_m']})"))
            checks.append(("not_too_early", gap <= c["max_stop_gap_m"], f"stopped {m['stop_gap_m']} m before it (limit {c['max_stop_gap_m']})"))
        m["checks"] = [{"name": n, "passed": bool(ok), "detail": d} for n, ok, d in checks]
        m["passed"] = all(ok for _, ok, _ in checks)
        return m


class SilRunner(Node):
    def __init__(self, scenarios: dict, scene: dict, out: str):
        super().__init__("sil_runner", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.scene, self.out = scene, out
        self.monitors = {sc["name"]: ScenarioMonitor(sc, scene) for sc in scenarios["scenarios"]}
        self.sim_status = None
        self.clock_t = None
        self.frames = 0
        os.makedirs(os.path.join(out, "frames"), exist_ok=True)
        self.create_subscription(String, "/sil/sim_status", lambda m: setattr(self, "sim_status", m.data), LATCHED)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.create_subscription(CompressedImage, "/sil/frame", self.on_frame, QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.path_pubs, self.capture_pub = {}, self.create_publisher(String, "/sil/capture", 10)
        self.done_pub = self.create_publisher(String, "/sil/done", LATCHED)
        for name, mon in self.monitors.items():
            self.create_subscription(Odometry, f"/{mon.robot}/odom", lambda m, mon=mon: mon.on_odom(self.stamp(m), m), 50)
            self.create_subscription(String, f"/{mon.robot}/nav_state",
                                     lambda m, mon=mon: mon.on_nav_state(self.clock_t or 0.0, json.loads(m.data)), 20)
            self.path_pubs[name] = self.create_publisher(Path, f"/{mon.robot}/goal_path", LATCHED)

    @staticmethod
    def stamp(m) -> float:
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_clock(self, m: Clock) -> None:
        self.clock_t = m.clock.sec + m.clock.nanosec * 1e-9

    def on_frame(self, m: CompressedImage) -> None:
        name = os.path.basename(m.header.frame_id) or f"frame_{self.frames:04d}.png"
        with open(os.path.join(self.out, "frames", name), "wb") as f:
            f.write(bytes(m.data))
        self.frames += 1

    def send_paths(self) -> None:
        for name, mon in self.monitors.items():
            msg = Path()
            msg.header.frame_id = f"{mon.robot}/odom"
            for x, y in mon.path_in_odom_frame():
                ps = PoseStamped()
                ps.header.frame_id = msg.header.frame_id
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
            self.path_pubs[name].publish(msg)
            mon.t_start = self.clock_t
            self.get_logger().info(f"[{name}] goal path sent to /{mon.robot}/goal_path at t_sim={self.clock_t:.2f}s "
                                   f"(odom frame: {'relative' if mon.odom_is_relative else 'world'})")


def spin_until(node: Node, cond, wall_timeout: float, what: str) -> bool:
    end = time.time() + wall_timeout
    last = 0.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if cond():
            return True
        if time.time() - last > 30:
            node.get_logger().info(f"waiting for {what} ...")
            last = time.time()
    return False


def write_junit(path: str, results: dict) -> None:
    cases, failures = [], 0
    for sname, r in results.items():
        for c in r["checks"]:
            body = "" if c["passed"] else f'<failure message="{escape(c["detail"], {chr(34): "&quot;"})}"/>'
            failures += 0 if c["passed"] else 1
            cases.append(f'  <testcase classname="sil.{sname}" name="{c["name"]}" time="{r.get("sim_time_s") or 0}">'
                         f'{body}<system-out>{escape(c["detail"])}</system-out></testcase>')
    n = len(cases)
    with open(path, "w") as f:
        f.write(f'<?xml version="1.0" encoding="UTF-8"?>\n<testsuite name="nova_carter_sil" tests="{n}" failures="{failures}">\n')
        f.write("\n".join(cases) + "\n</testsuite>\n")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenarios", required=True)
    ap.add_argument("--scene", required=True)
    ap.add_argument("--params", default="", help="nav params file under test (recorded in metrics)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    scenarios, scene = yaml.safe_load(open(a.scenarios)), yaml.safe_load(open(a.scene))
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = SilRunner(scenarios, scene, a.out)
    log = node.get_logger()
    t_wall0 = time.time()

    def write_infra(reason: str) -> int:
        with open(os.path.join(a.out, "infra_error.txt"), "w") as f:
            f.write(reason + "\n")
        log.error(reason)
        return 2

    ok = spin_until(node, lambda: node.sim_status == "ready" and node.clock_t is not None
                    and all(m.last is not None for m in node.monitors.values()),
                    scenarios.get("startup_timeout_wall_s", 1800), "simulator (/sil/sim_status, /clock, odom)")
    if not ok:
        return write_infra(f"simulator not ready after {time.time() - t_wall0:.0f}s: status={node.sim_status} clock={node.clock_t}")
    startup_s = time.time() - t_wall0
    log.info(f"simulator ready after {startup_s:.0f}s wall; running {len(node.monitors)} scenarios concurrently")
    spin_until(node, lambda: False, 2.0, "settle")             # let the robots settle on their wheels
    node.send_paths()
    t_run0 = time.time()
    max_timeout = max(m.sc["timeout_sim_s"] for m in node.monitors.values())
    finished = spin_until(node, lambda: all(m.done for m in node.monitors.values()), 60 + 20 * max_timeout, "scenarios")
    for mon in node.monitors.values():
        if not mon.done:
            mon.finish(node.clock_t or 0.0, timeout=True)
    run_wall = time.time() - t_run0
    node.capture_pub.publish(String(data="end"))
    spin_until(node, lambda: False, 3.0, "end frames")
    node.done_pub.publish(String(data="done"))
    spin_until(node, lambda: node.sim_status in ("finished", "watchdog"), 90, "simulator shutdown")
    spin_until(node, lambda: False, 2.0, "last frames")

    results = {name: mon.results() for name, mon in node.monitors.items()}
    passed = all(r["passed"] for r in results.values()) and finished
    metrics = {
        "passed": passed, "params_file": a.params, "startup_wall_s": round(startup_s, 1),
        "scenario_wall_s": round(run_wall, 1), "frames": node.frames, "scenarios": results,
        "kpi": {"route_time_s": results.get("aisle_route", {}).get("route_time_s")},
    }
    with open(os.path.join(a.out, "metrics.json"), "w") as f:
        json.dump(metrics, f, indent=2)
    with open(os.path.join(a.out, "trace.json"), "w") as f:
        json.dump({n: m.trace for n, m in node.monitors.items()}, f)
    write_junit(os.path.join(a.out, "junit.xml"), results)

    print("\n================ SIL RESULTS ================", flush=True)
    for name, r in results.items():
        print(f"{'PASS' if r['passed'] else 'FAIL'}  {name}", flush=True)
        for c in r["checks"]:
            print(f"   {'ok ' if c['passed'] else 'XX '} {c['name']:<14} {c['detail']}", flush=True)
    print(f"KPI route_time_s = {metrics['kpi']['route_time_s']}   frames archived = {node.frames}", flush=True)
    print(f"VERDICT: {'PASS' if passed else 'FAIL'}", flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
