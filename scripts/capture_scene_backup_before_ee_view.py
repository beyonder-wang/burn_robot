import os
import glob
import time

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp


# ============================================================
# 基础配置
# ============================================================

SCENE_PATH = os.environ.get("CAPTURE_SCENE_PATH", "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e.usda")
OUT_ROOT = os.environ.get("CAPTURE_OUT_ROOT", "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/scene_check")

# 从环境变量读取视角：
# CAPTURE_VIEW=overview
# CAPTURE_VIEW=closeup
# CAPTURE_VIEW=detection
# CAPTURE_VIEW=all
VIEW_MODE = os.environ.get("CAPTURE_VIEW", "overview").strip().lower()

VALID_VIEWS = {"overview", "closeup", "detection", "all"}

if VIEW_MODE not in VALID_VIEWS:
    raise ValueError(
        f"[CAPTURE] Invalid CAPTURE_VIEW={VIEW_MODE}. "
        f"Valid options are: {sorted(VALID_VIEWS)}"
    )

os.makedirs(OUT_ROOT, exist_ok=True)


# ============================================================
# 启动 Isaac Sim
# ============================================================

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
print("[CAPTURE] View mode:", VIEW_MODE)
print("=" * 80)


# ============================================================
# 加载场景
# ============================================================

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


# ============================================================
# 检查关键对象是否存在
# ============================================================

important_prims = [
    "/World/MedicalBed",
    "/World/SkinPatch",
    "/World/Wound_Mild",
    "/World/Wound_Moderate",
    "/World/Wound_Severe",
    "/World/ToolTray",
    "/World/MedicalMonitor",
    "/World/TreatmentLamp",
]

print("[CAPTURE] Important prims:")
for p in important_prims:
    prim = stage.GetPrimAtPath(p)
    print(" ", p, "valid=", prim.IsValid())


# ============================================================
# 设置截图专用光源
# ============================================================

for path in ["/World/CaptureDomeLight", "/World/CaptureSunLight"]:
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        stage.RemovePrim(path)

dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/CaptureDomeLight"))
dome.CreateIntensityAttr(105.0)
dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))

sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/CaptureSunLight"))
sun.CreateIntensityAttr(155.0)
sun.CreateAngleAttr(0.8)

for _ in range(100):
    simulation_app.update()


# ============================================================
# 相机视角配置
# ============================================================

VIEW_CONFIGS = {
    # 完整展示医疗床、双机械臂、器械托盘
    "overview": {
        "position": (2.35, -3.10, 1.95),
        "look_at": (0.05, 0.0, 0.88),
        "focal_length": 26,
    },

    # 近景展示创面、护栏、器械托盘、机械臂末端
    "closeup": {
        "position": (1.55, -2.15, 1.55),
        "look_at": (0.02, 0.0, 0.92),
        "focal_length": 32,
    },

    # 俯视创面区域，后续视觉检测用
    "detection": {
        "position": (0.0, -0.05, 2.35),
        "look_at": (0.03, 0.0, 0.99),
        "focal_length": 42,
    },
}


def render_one_view(view_name: str):
    cfg = VIEW_CONFIGS[view_name]
    out_dir = os.path.join(OUT_ROOT, view_name)
    os.makedirs(out_dir, exist_ok=True)

    print("=" * 80)
    print(f"[CAPTURE] Rendering view: {view_name}")
    print(f"[CAPTURE] Output dir: {out_dir}")
    print(f"[CAPTURE] Camera position: {cfg['position']}")
    print(f"[CAPTURE] Camera look_at: {cfg['look_at']}")
    print(f"[CAPTURE] Focal length: {cfg['focal_length']}")
    print("=" * 80)

    camera = rep.create.camera(
        position=cfg["position"],
        look_at=cfg["look_at"],
        focal_length=cfg["focal_length"],
    )

    render_product = rep.create.render_product(camera, (1280, 720))

    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(
        output_dir=out_dir,
        rgb=True,
    )
    writer.attach([render_product])

    for i in range(10):
        rep.orchestrator.step()
        simulation_app.update()
        time.sleep(0.05)

    writer.detach()

    for _ in range(20):
        simulation_app.update()

    files = sorted(glob.glob(os.path.join(out_dir, "*")))
    print(f"[CAPTURE] Output files for {view_name}:")
    for f in files:
        print(" -", f)

    print(f"[CAPTURE] Done view: {view_name}")


# ============================================================
# 执行截图
# ============================================================

if VIEW_MODE == "all":
    for view in ["overview", "closeup", "detection"]:
        render_one_view(view)
else:
    render_one_view(VIEW_MODE)

print("=" * 80)
print("[CAPTURE] All requested views done.")
print("=" * 80)

simulation_app.close()