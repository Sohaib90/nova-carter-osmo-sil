"""Phase-1 GPU smoke: boot Isaac Sim headless, render one RTX frame, check it is not blank."""
import os
import sys
import time

t0 = time.time()
from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": 640, "height": 360})
print(f"[boot] SimulationApp up in {time.time() - t0:.1f}s", flush=True)

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from PIL import Image  # noqa: E402

out = sys.argv[1] if len(sys.argv) > 1 else "/tmp"
with rep.new_layer():
    rep.create.light(light_type="Dome", intensity=1000)
    rep.create.plane(scale=10, position=(0, 0, 0))
    rep.create.cube(position=(0, 0, 0.5), scale=1.0)
    cam = rep.create.camera(position=(4, 4, 3), look_at=(0, 0, 0.5))
    rp = rep.create.render_product(cam, (640, 360))
ann = rep.AnnotatorRegistry.get_annotator("rgb")
ann.attach(rp)
for _ in range(20):
    rep.orchestrator.step(rt_subframes=4, delta_time=0.0)
rgb = np.asarray(ann.get_data())[..., :3]
luma = float(rgb.mean())
Image.fromarray(rgb.astype(np.uint8)).save(f"{out}/boot_frame.png")
print(f"[boot] frame {rgb.shape} mean_luma={luma:.1f} total={time.time() - t0:.1f}s", flush=True)
if luma <= 5.0:
    print("[boot] FAIL: blank frame", flush=True)
    os._exit(3)
app.close()
