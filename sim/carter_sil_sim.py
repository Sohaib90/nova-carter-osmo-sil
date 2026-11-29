"""Nova Carter SIL simulator (Isaac Sim 6.2, PhysX, headless).

Builds a small warehouse from sim/scene.yaml, spawns one Nova Carter per scenario and bridges each robot to
ROS 2 Jazzy:

  OmniGraph (isaacsim.ros2.bridge), per robot, play-gated:
    /clock                      <- IsaacReadSimulationTime
    /<robot>/odom, /tf          <- IsaacComputeOdometry(chassis)        (ground-truth chassis motion)
    /<robot>/cmd_vel            -> DifferentialController -> IsaacArticulationController(wheel joints)
  rclpy, inside Kit:
    /<robot>/scan               <- 2D "lidar" from PhysX scene-query raycasts against the colliders
    /sil/sim_status             -> "ready" / "finished"  (transient local)
    /sil/frame                  -> PNG frames (overhead + chase cameras) for the test runner to archive
    /sil/capture   (String tag) -> capture a tagged frame now
    /sil/done                   -> capture final frames, publish "finished", exit 0

The test runner (tests/sil/sil_runner.py) is the judge; this process only simulates.
"""
from __future__ import annotations

import argparse
import io
import math
import os
import sys
import time

import yaml

ap = argparse.ArgumentParser()
ap.add_argument("--scene", default=os.path.join(os.path.dirname(__file__), "scene.yaml"))
ap.add_argument("--out", default="/tmp/sil_sim_out")
ap.add_argument("--no-frames", action="store_true")
ap.add_argument("--no-lidar", action="store_true")
ap.add_argument("--no-graphs", action="store_true")
ap.add_argument("--probe-seconds", type=float, default=0.0, help="debug: log poses, exit after N sim seconds")
args, _unknown = ap.parse_known_args()
SCENE = yaml.safe_load(open(args.scene))
os.makedirs(os.path.join(args.out, "frames"), exist_ok=True)
T0 = time.time()


def log(msg: str) -> None:
    print(f"[sil-sim {time.time() - T0:7.1f}s] {msg}", flush=True)


from isaacsim import SimulationApp  # noqa: E402

RES = tuple(SCENE["cameras"]["resolution"])
app = SimulationApp({"headless": True, "width": RES[0], "height": RES[1], "renderer": "RaytracedLighting"})
log("SimulationApp started")

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

app_utils.enable_extension("isaacsim.ros2.bridge")
app_utils.enable_extension("isaacsim.robot.wheeled_robots.nodes")
app.update()

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.experimental.utils.stage import is_stage_loading  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from omni.physx import get_physx_interface, get_physx_scene_query_interface  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, PhysicsSchemaTools, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

import rclpy  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import CompressedImage, LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.Xform.Define(stage, "/World")

# ------------------------------------------------------------------------------------------------ scene
_materials: dict[str, str] = {}


def material(name: str, rgb, roughness: float = 0.6, metallic: float = 0.0) -> str:
    if name in _materials:
        return _materials[name]
    path = f"/World/Looks/{name}"
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    _materials[name] = path
    return path


def box(path: str, center, size, mat: str | None = None, collider: bool = False, visible: bool = True):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube)
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    if mat:
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(UsdShade.Material.Get(stage, mat))
    if collider:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    if not visible:
        UsdGeom.Imageable(cube).MakeInvisible()
    return cube


def build_world() -> None:
    UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    stage.GetPrimAtPath("/World/PhysicsScene").GetAttribute("physics:gravityMagnitude").Set(9.81)
    dome = UsdLux.DomeLight.Define(stage, "/World/Dome")
    dome.CreateIntensityAttr(600)
    sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
    sun.CreateIntensityAttr(2200)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35, 25, 0))

    # Physics ground = an infinite PhysX plane. (A giant box collider gave position-dependent wheel contacts:
    # robots sank and slid at some spots.) The box below is only the visible floor.
    PhysicsSchemaTools.addGroundPlane(stage, "/World/GroundPlane", "Z", 1.0, Gf.Vec3f(0, 0, 0), Gf.Vec3f(0.5))
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/GroundPlane")).MakeInvisible()
    box("/World/Floor", (5.0, -1.5, -0.05), (34.0, 26.0, 0.1), material("floor", (0.16, 0.17, 0.19), 0.8))
    tape = material("tape", (0.95, 0.75, 0.05), 0.5)
    for i, y in enumerate((-1.6, 1.35, -2.9, -6.1)):                       # aisle edge markings
        box(f"/World/Tape/t{i}", (5.0, y, 0.002), (8.0, 0.06, 0.004), tape)

    rack_mat = material("rack", (0.95, 0.42, 0.05), 0.45, 0.3)
    beam_mat = material("beam", (0.07, 0.25, 0.65), 0.4, 0.4)
    carton = [material(f"carton{i}", c, 0.8) for i, c in enumerate(
        [(0.62, 0.45, 0.28), (0.70, 0.55, 0.36), (0.55, 0.40, 0.25), (0.82, 0.80, 0.74)])]
    rng = np.random.default_rng(7)
    for name, ob in SCENE["obstacles"].items():
        cx, cy, cz = ob["center"]
        sx, sy, sz = ob["size"]
        # one invisible collider per obstacle: this is what PhysX, the lidar and the judge all use
        box(f"/World/Obstacles/{name}", ob["center"], ob["size"], collider=True, visible=False)
        if ob["kind"] == "rack":
            x0, x1 = cx - sx / 2, cx + sx / 2
            for k, x in enumerate(np.linspace(x0 + 0.05, x1 - 0.05, 5)):
                for s in (-1, 1):
                    box(f"/World/Racks/{name}/up{k}_{s + 1}", (x, cy + s * (sy / 2 - 0.05), cz), (0.08, 0.08, sz), rack_mat)
            for lvl, z in enumerate((0.15, 0.95, 1.75)):
                for s in (-1, 1):
                    box(f"/World/Racks/{name}/beam{lvl}_{s + 1}", (cx, cy + s * (sy / 2 - 0.05), z), (sx, 0.06, 0.1), beam_mat)
                for b in range(8):
                    bx = x0 + 0.5 + b * (sx - 1.0) / 7
                    h = float(rng.uniform(0.35, 0.6))
                    box(f"/World/Racks/{name}/c{lvl}_{b}", (bx, cy, z + 0.05 + h / 2),
                        (float(rng.uniform(0.55, 0.8)), sy * 0.8, h), carton[int(rng.integers(0, 4))])
        elif ob["kind"] == "pallet":
            box(f"/World/Pallet/{name}/base", (cx, cy, 0.075), (sx, sy, 0.15), material("pallet", (0.55, 0.38, 0.2), 0.9))
            box(f"/World/Pallet/{name}/load", (cx, cy, 0.15 + (sz - 0.15) / 2), (sx * 0.98, sy * 0.98, sz - 0.15),
                material("wrap", (0.78, 0.86, 0.92), 0.25))
            box(f"/World/Pallet/{name}/label", (cx - sx / 2 - 0.005, cy, 0.8), (0.01, 0.5, 0.3), material("label", (0.85, 0.1, 0.1)))


def yaw_quat(yaw: float) -> Gf.Quatd:
    return Gf.Quatd(math.cos(yaw / 2), Gf.Vec3d(0, 0, math.sin(yaw / 2)))


def spawn_robots(assets_root: str) -> dict:
    rc = SCENE["robot"]
    robots = {}
    for name, cfg in SCENE["robots"].items():
        path = f"/World/{name}"
        prim = stage.DefinePrim(path, "Xform")
        prim.GetReferences().AddReference(assets_root + rc["usd"])
        x, y, yaw = cfg["start"]
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, float(rc.get("spawn_z", 0.15))))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(yaw_quat(yaw))
        robots[name] = {"path": path, "chassis": f"{path}/{rc['chassis']}", "start": (x, y, yaw)}
    return robots


def finalize_robot(name: str, r: dict) -> None:
    """After the reference loads: drop the unused RTX sensors, read the real wheel separation."""
    sensors = stage.GetPrimAtPath(f"{r['chassis']}/sensors")
    if sensors.IsValid():
        sensors.SetActive(False)                      # 3 RTX lidars + ~12 cameras we don't need (VRAM, assets)
    ys = []
    for j in SCENE["robot"]["wheel_joints"]:
        jp = stage.GetPrimAtPath(f"{r['path']}/{j}")
        ys.append(jp.GetAttribute("physics:localPos0").Get()[1])
    r["wheel_distance"] = abs(ys[0] - ys[1])
    log(f"{name}: wheel_distance={r['wheel_distance']:.4f} m (from joint localPos0)")


# ------------------------------------------------------------------------------------------- ROS bridge
def build_graphs(robots: dict) -> None:
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/ROS2_Clock", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            keys.SET_VALUES: [("PublishClock.inputs:topicName", "/clock")],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
            ],
        },
    )
    rc = SCENE["robot"]
    dt = float(SCENE["physics_dt"])
    for name, r in robots.items():
        og.Controller.edit(
            {"graph_path": f"/ROS2_{name}", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("ComputeOdom", "isaacsim.core.nodes.IsaacComputeOdometry"),
                    ("PublishOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
                    ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ("SubscribeTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
                    ("BreakLin", "omni.graph.nodes.BreakVector3"),
                    ("BreakAng", "omni.graph.nodes.BreakVector3"),
                    ("DiffCtrl", "isaacsim.robot.wheeled_robots.DifferentialController"),
                    ("ArtCtrl", "isaacsim.core.nodes.IsaacArticulationController"),
                ],
                keys.SET_VALUES: [
                    ("ComputeOdom.inputs:chassisPrim", [r["chassis"]]),
                    ("PublishOdom.inputs:topicName", f"/{name}/odom"),
                    ("PublishOdom.inputs:odomFrameId", f"{name}/odom"),
                    ("PublishOdom.inputs:chassisFrameId", f"{name}/base_link"),
                    ("PublishTF.inputs:topicName", "/tf"),
                    ("PublishTF.inputs:targetPrims", [r["chassis"]]),
                    ("SubscribeTwist.inputs:topicName", f"/{name}/cmd_vel"),
                    ("DiffCtrl.inputs:wheelRadius", float(rc["wheel_radius"])),
                    ("DiffCtrl.inputs:wheelDistance", float(r["wheel_distance"])),
                    ("DiffCtrl.inputs:dt", dt),
                    ("DiffCtrl.inputs:maxLinearSpeed", 2.0),
                    ("DiffCtrl.inputs:maxAngularSpeed", 3.0),
                    ("DiffCtrl.inputs:maxWheelSpeed", 30.0),
                    ("DiffCtrl.inputs:maxAcceleration", 20.0),
                    ("DiffCtrl.inputs:maxDeceleration", 20.0),
                    ("DiffCtrl.inputs:maxAngularAcceleration", 40.0),
                    ("ArtCtrl.inputs:robotPath", r["chassis"]),
                    ("ArtCtrl.inputs:jointNames", list(rc["wheel_joints"])),
                ],
                keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ComputeOdom.inputs:execIn"),
                    ("ComputeOdom.outputs:execOut", "PublishOdom.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "PublishOdom.inputs:timeStamp"),
                    ("ComputeOdom.outputs:position", "PublishOdom.inputs:position"),
                    ("ComputeOdom.outputs:orientation", "PublishOdom.inputs:orientation"),
                    ("ComputeOdom.outputs:linearVelocity", "PublishOdom.inputs:linearVelocity"),
                    ("ComputeOdom.outputs:angularVelocity", "PublishOdom.inputs:angularVelocity"),
                    ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                    ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                    ("OnPlaybackTick.outputs:tick", "SubscribeTwist.inputs:execIn"),
                    ("SubscribeTwist.outputs:linearVelocity", "BreakLin.inputs:tuple"),
                    ("SubscribeTwist.outputs:angularVelocity", "BreakAng.inputs:tuple"),
                    ("OnPlaybackTick.outputs:tick", "DiffCtrl.inputs:execIn"),
                    ("BreakLin.outputs:x", "DiffCtrl.inputs:linearVelocity"),
                    ("BreakAng.outputs:z", "DiffCtrl.inputs:angularVelocity"),
                    ("OnPlaybackTick.outputs:tick", "ArtCtrl.inputs:execIn"),
                    ("DiffCtrl.outputs:velocityCommand", "ArtCtrl.inputs:velocityCommand"),
                ],
            },
        )
    log("OmniGraph ROS 2 bridge graphs created (play-gated)")


# --------------------------------------------------------------------------------- ground-truth pose
_pose_backend = None


def chassis_pose(path: str) -> tuple[float, float, float, float]:
    """World (x, y, z, yaw) of a rigid body / articulation link, straight from PhysX."""
    global _pose_backend
    t = get_physx_interface().get_rigidbody_transformation(path)
    if t and t.get("ret_val", False):
        p, q = t["position"], t["rotation"]          # q = (x, y, z, w)
        qx, qy, qz, qw = q[0], q[1], q[2], q[3]
        _pose_backend = "physx"
    else:  # fallback: USD (may lag Fabric)
        m = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(0)
        p = m.ExtractTranslation()
        r = m.ExtractRotationQuat()
        qw, (qx, qy, qz) = r.GetReal(), r.GetImaginary()
        _pose_backend = "usd"
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return float(p[0]), float(p[1]), float(p[2]), yaw


# ------------------------------------------------------------------------------------------- 2D lidar
class RaycastLidar:
    def __init__(self, robot_name: str, robot: dict):
        c = SCENE["robot"]["lidar"]
        self.robot_prefix = robot["path"]
        self.chassis = robot["chassis"]
        self.offset = c["offset"]
        self.angles = np.deg2rad(np.arange(c["angle_min_deg"], c["angle_max_deg"] + 1e-6, c["angle_step_deg"]))
        self.rmin, self.rmax = float(c["range_min"]), float(c["range_max"])
        self.sq = get_physx_scene_query_interface()
        self.frame = f"{robot_name}/lidar_link"

    def scan(self) -> list[float]:
        x, y, z, yaw = chassis_pose(self.chassis)
        ox = x + math.cos(yaw) * self.offset[0] - math.sin(yaw) * self.offset[1]
        oy = y + math.sin(yaw) * self.offset[0] + math.cos(yaw) * self.offset[1]
        oz = z + self.offset[2]
        out = []
        for a in self.angles:
            d = (math.cos(yaw + a), math.sin(yaw + a), 0.0)
            best = [math.inf]

            def report(hit, best=best):
                path = hit.rigid_body or hit.collision
                if path and not str(path).startswith(self.robot_prefix):
                    best[0] = min(best[0], hit.distance)
                return True                                # keep going: skip our own colliders

            self.sq.raycast_all((ox, oy, oz), d, self.rmax, report)
            r = best[0]
            out.append(r if self.rmin <= r <= self.rmax else math.inf)
        return out


# --------------------------------------------------------------------------------------------- cameras
def look_at_xform(cam_prim, eye, target) -> None:
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
    xf = UsdGeom.Xformable(cam_prim)
    ops = xf.GetOrderedXformOps()
    op = ops[0] if ops else xf.AddTransformOp()
    op.Set(view.GetInverse())


def make_camera(name: str, focal: float):
    cam = UsdGeom.Camera.Define(stage, f"/World/Cameras/{name}")
    cam.CreateFocalLengthAttr(focal)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * RES[1] / RES[0])
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200.0))
    rp = rep.create.render_product(str(cam.GetPath()), RES)
    ann = rep.AnnotatorRegistry.get_annotator("rgb")
    ann.attach(rp)
    return cam.GetPrim(), ann


# ---------------------------------------------------------------------------------------------- main
def main() -> int:
    assets_root = get_assets_root_path()
    if not assets_root:
        log("ERROR: no Isaac Sim asset root")
        return 2
    build_world()
    robots = spawn_robots(assets_root)
    for _ in range(5):
        app.update()
    while is_stage_loading():
        app.update()
    for name, r in robots.items():
        finalize_robot(name, r)
    if not args.no_graphs:
        build_graphs(robots)

    cams = {}
    if not args.no_frames:
        cc = SCENE["cameras"]
        cams["overhead"] = make_camera("overhead", cc["overhead"]["focal_length"])
        look_at_xform(cams["overhead"][0], cc["overhead"]["eye"], cc["overhead"]["target"])
        cams["chase"] = make_camera("chase", cc["chase"]["focal_length"])

    SimulationManager.setup_simulation(dt=float(SCENE["physics_dt"]), device="cpu")
    app.update()

    # rclpy side of the bridge (scan + SIL control plane)
    rclpy.init()
    node = rclpy.create_node("carter_sil_sim")
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_pub = node.create_publisher(String, "/sil/sim_status", latched)
    frame_pub = node.create_publisher(CompressedImage, "/sil/frame", QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
    scan_pubs = {n: node.create_publisher(LaserScan, f"/{n}/scan", 10) for n in robots}
    lidars = {n: RaycastLidar(n, r) for n, r in robots.items()}
    state = {"done": False, "capture": []}
    node.create_subscription(String, "/sil/done", lambda m: state.update(done=True), 10)
    node.create_subscription(String, "/sil/capture", lambda m: state["capture"].append(m.data), 10)

    timeline = omni.timeline.get_timeline_interface()
    lc = SCENE["robot"]["lidar"]
    scan_period = 1.0 / float(lc["rate_hz"])

    def sim_time() -> float:
        return float(timeline.get_current_time())

    def stamp(msg, t: float):
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = int((t - int(t)) * 1e9)

    def publish_scans(t: float):
        for n, lidar in lidars.items():
            m = LaserScan()
            stamp(m, t)
            m.header.frame_id = lidar.frame
            m.angle_min, m.angle_max = float(lidar.angles[0]), float(lidar.angles[-1])
            m.angle_increment = float(math.radians(lc["angle_step_deg"]))
            m.scan_time, m.range_min, m.range_max = scan_period, lidar.rmin, lidar.rmax
            m.ranges = lidar.scan()
            scan_pubs[n].publish(m)

    n_frames = {"count": 0}

    def capture(cam: str, tag: str, t: float):
        prim, ann = cams[cam]
        if cam == "chase":
            cc = SCENE["cameras"]["chase"]
            x, y, _, yaw = chassis_pose(robots[cc["follow"]]["chassis"])
            eye = (x - cc["back"] * math.cos(yaw), y - cc["back"] * math.sin(yaw), cc["height"])
            tgt = (x + cc["ahead"] * math.cos(yaw), y + cc["ahead"] * math.sin(yaw), 0.4)
            look_at_xform(prim, eye, tgt)
        data = ann.get_data()
        if data is None or getattr(data, "size", 0) == 0:
            return
        rgb = np.asarray(data)[..., :3].astype(np.uint8)
        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, format="PNG", optimize=True)
        png = buf.getvalue()
        fname = f"{tag}_{cam}_{t:07.2f}.png"
        with open(os.path.join(args.out, "frames", fname), "wb") as f:
            f.write(png)
        m = CompressedImage()
        stamp(m, t)
        m.header.frame_id = fname
        m.format = "png"
        m.data = png
        frame_pub.publish(m)
        n_frames["count"] += 1

    app_utils.play()
    app.update()
    log(f"playing; physics dt={SCENE['physics_dt']}, robots={list(robots)}")
    status_pub.publish(String(data="ready"))

    next_scan, next_cap = 0.0, {c: 0.0 for c in cams}
    wall_budget = float(SCENE["max_wall_time_s"])
    frames, last_report = 0, time.time()
    while app.is_running():
        app.update()
        frames += 1
        t = sim_time()
        if args.probe_seconds:
            if frames % 30 == 0:
                log("PROBE t=%.2f " % t + " ".join(f"{n}=({x:.3f},{y:.3f},{z:.3f},{math.degrees(w):.1f}deg)"
                    for n, r in robots.items() for x, y, z, w in [chassis_pose(r["chassis"])]))
            if t > args.probe_seconds:
                return 0
        if t >= next_scan and not args.no_lidar:
            publish_scans(t)
            next_scan = t + scan_period
        for c in cams:
            if t >= next_cap[c]:
                capture(c, "periodic", t)
                next_cap[c] = t + float(SCENE["cameras"][c]["period_s"])
        while state["capture"]:
            tag = state["capture"].pop(0)
            for c in cams:
                capture(c, tag, t)
        rclpy.spin_once(node, timeout_sec=0.0)
        if time.time() - last_report > 15:
            poses = {n: tuple(round(v, 2) for v in chassis_pose(r["chassis"])[:2]) for n, r in robots.items()}
            log(f"t_sim={t:6.1f}s steps={frames} rt_factor={t / max(time.time() - T0, 1e-3):.2f} "
                f"pose_backend={_pose_backend} poses={poses} frames={n_frames['count']}")
            last_report = time.time()
        if state["done"]:
            log("received /sil/done: final frames, then exit")
            for _ in range(3):
                app.update()
            for c in cams:
                capture(c, "final", sim_time())
            status_pub.publish(String(data="finished"))
            end = time.time() + 3.0
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            return 0
        if t > float(SCENE["max_sim_time_s"]) or time.time() - T0 > wall_budget:
            log("watchdog: sim/wall time budget exceeded")
            status_pub.publish(String(data="watchdog"))
            return 3
    return 0


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    except Exception as e:  # noqa: BLE001
        import traceback

        traceback.print_exc()
        log(f"FATAL: {e}")
        rc = 1
    log(f"exit {rc}")
    sys.stdout.flush()
    os._exit(rc)  # Kit shutdown can hang in containers; outputs are already written/published
