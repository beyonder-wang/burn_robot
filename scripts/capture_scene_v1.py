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

for _ in range(180):
    simulation_app.update()

stage = ctx.get_stage()
print("[CAPTURE] Stage:", stage)

if stage is None:
    print("[CAPTURE] ERROR: stage is None.")
    simulation_app.close()
    raise SystemExit(1)

print("[CAPTURE] Root prims:")
for prim in stage.GetPseudoRoot().GetChildren():
    print(" -", prim.GetPath(), prim.GetTypeName())

# 删除上一次脚本创建的临时灯光
for path in ["/World/CaptureDomeLight", "/World/CaptureSunLight"]:
    if stage.GetPrimAtPath(path):
        stage.RemovePrim(path)

# 使用较柔和的环境光，避免过曝
dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/CaptureDomeLight"))
dome.CreateIntensityAttr(700.0)
dome.CreateColorAttr(Gf.Vec3f(1.0, 1.0, 1.0))

# 加一个较弱的方向光，增强机械臂轮廓
sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/CaptureSunLight"))
sun.CreateIntensityAttr(450.0)
sun.CreateAngleAttr(0.7)

for _ in range(80):
    simulation_app.update()

# 用 Replicator 创建斜上方相机，比手动旋转 USD Camera 更稳
camera = rep.create.camera(
    position=(2.2, -2.8, 2.0),
    look_at=(0.0, 0.0, 0.65),
    focal_length=24,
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