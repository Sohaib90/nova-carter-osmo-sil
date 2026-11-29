"""Probe: what does Nova Carter look like in Isaac Sim 6.2, and do the APIs we need exist?"""
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "width": 320, "height": 180})

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

app_utils.enable_extension("isaacsim.ros2.bridge")
app_utils.enable_extension("isaacsim.robot.wheeled_robots.nodes")
app.update()

root = get_assets_root_path()
print("ASSET_ROOT", root, flush=True)
stage = omni.usd.get_context().get_stage()
UsdGeom.Xform.Define(stage, "/World")
carter = stage.DefinePrim("/World/Carter", "Xform")
carter.GetReferences().AddReference(root + "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd")
for _ in range(30):
    app.update()

for p in Usd.PrimRange(carter):
    t = p.GetTypeName()
    apis = [a for a in p.GetAppliedSchemas() if "Articulation" in a or "RigidBody" in a or "Lidar" in a]
    if t in ("PhysicsRevoluteJoint", "PhysicsFixedJoint", "Camera", "OmniLidar") or apis or p.GetPath().pathString.count("/") <= 4:
        extra = ""
        if t == "PhysicsRevoluteJoint":
            j = UsdPhysics.RevoluteJoint(p)
            extra = f"axis={j.GetAxisAttr().Get()} b0={j.GetBody0Rel().GetTargets()} b1={j.GetBody1Rel().GetTargets()}"
        print("PRIM", p.GetPath(), t, apis, extra, flush=True)

# wheel geometry: find wheel link bounds
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
for name in ("wheel_left", "wheel_right", "chassis_link"):
    for p in Usd.PrimRange(carter):
        if p.GetName() == name:
            r = cache.ComputeWorldBound(p).ComputeAlignedRange()
            print("BBOX", p.GetPath(), r.GetMin(), r.GetMax(), flush=True)
r = cache.ComputeWorldBound(carter).ComputeAlignedRange()
print("BBOX robot", r.GetMin(), r.GetMax(), flush=True)

reg = og.GraphRegistry() if hasattr(og, "GraphRegistry") else None
for nt in ["isaacsim.ros2.bridge.ROS2PublishOdometry", "isaacsim.ros2.bridge.ROS2PublishClock",
           "isaacsim.ros2.bridge.ROS2SubscribeTwist", "isaacsim.ros2.bridge.ROS2PublishTransformTree",
           "isaacsim.ros2.bridge.ROS2Context", "isaacsim.robot.wheeled_robots.DifferentialController",
           "isaacsim.core.nodes.IsaacArticulationController", "isaacsim.core.nodes.IsaacReadSimulationTime",
           "isaacsim.core.nodes.IsaacComputeOdometry", "omni.graph.action.OnPlaybackTick"]:
    try:
        ok = og.get_node_type(nt) is not None and og.get_node_type(nt).is_valid()
    except Exception as e:  # noqa: BLE001
        ok = f"err {e}"
    print("NODETYPE", nt, ok, flush=True)

try:
    import rclpy  # noqa: F401
    from geometry_msgs.msg import Twist  # noqa: F401
    from sensor_msgs.msg import LaserScan  # noqa: F401
    print("RCLPY ok", rclpy.__file__, flush=True)
except Exception as e:  # noqa: BLE001
    print("RCLPY FAIL", e, flush=True)

app.close()
sys.exit(0)
