import os
import glob
import time

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp

SCENE_PATH = "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e.usda"
OUT_DIR = "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/scene_check"

os.makedirs(OUT_DIR, exist_ok=True)

simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting",
    "width": 1280,
    "height": 720,
})

import omni.usd
import omni.replicator.core as rep
from pxr import UsdLux, Sdf, Gf

print("=" * 80)
print("[CAPTURE] Opening scene:", SCENE_PATH)
print("=" * 80)

ctx = omni.usd.get_context()
ctx.open_stage(SCENE_PATH)

for _ in range(220):
    simulation_app.update()

stage = ctx.get_stage()
print("[CAPTURE] Stage:", stage)

if stage is None:
    print("[CAPTURE] ERROR: stage is None.")
    simulation_app.close()
    raise SystemExit(1)

print("[CAPTURE] Important prims:")
for p in [
    "/World/MedicalBed",
    "/World/SkinPatch",
    "/World/Wound_Mild",
    "/World/Wound_Moderate",
    "/World/Wound_Severe",
    "/World/ToolTray",
    "/World/MedicalMonitor",
    "/World/TreatmentLamp",
]:
    prim = stage.GetPrimAtPath(p)
    print(" ", p, "valid=", prim.IsValid())

for path in ["/World/CaptureDomeLight", "/World/CaptureSunLight"]:
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        stage.RemovePrim(path)

dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/CaptureDomeLight"))
dome.CreateIntensityAttr(110.0)
dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))

sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/CaptureSunLight"))
sun.CreateIntensityAttr(160.0)
sun.CreateAngleAttr(0.8)

for _ in range(100):
    simulation_app.update()

camera = rep.create.camera(
    position=(1.65, -2.25, 1.55),
    look_at=(0.02, 0.0, 0.88),
    focal_length=30,
)

render_product = rep.create.render_product(camera, (1280, 720))

writer = rep.WriterRegistry.get("BasicWriter")
writer.initialize(
    output_dir=OUT_DIR,
    rgb=True,
)
writer.attach([render_product])

print("[CAPTURE] Rendering frames...")

for i in range(10):
    rep.orchestrator.step()
    simulation_app.update()
    time.sleep(0.05)

writer.detach()

for _ in range(20):
    simulation_app.update()

files = sorted(glob.glob(os.path.join(OUT_DIR, "*")))
print("[CAPTURE] Output files:")
for f in files:
    print(" -", f)

print("[CAPTURE] Done.")
simulation_app.close()
