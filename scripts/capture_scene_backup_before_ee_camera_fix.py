import os
import glob
import time
import shutil
from pathlib import Path

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp


SCENE_PATH = os.environ.get(
    "CAPTURE_SCENE_PATH",
    "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e.usda",
)

OUT_ROOT = os.environ.get(
    "CAPTURE_OUT_ROOT",
    "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/scene_check",
)

CAPTURE_VIEW = os.environ.get("CAPTURE_VIEW", "overview").strip()

WIDTH = int(os.environ.get("CAPTURE_WIDTH", "1280"))
HEIGHT = int(os.environ.get("CAPTURE_HEIGHT", "720"))
FRAMES = int(os.environ.get("CAPTURE_FRAMES", "12"))

VALID_VIEWS = {
    "overview",
    "closeup",
    "detection",
    "right_tool_check",
    "wound_top",
    "all",
}

if CAPTURE_VIEW not in VALID_VIEWS:
    raise ValueError(
        f"[CAPTURE] Invalid CAPTURE_VIEW={CAPTURE_VIEW}. "
        f"Valid options are: {sorted(list(VALID_VIEWS))}"
    )


simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting",
    "width": WIDTH,
    "height": HEIGHT,
})


import omni.usd
import omni.replicator.core as rep
from pxr import UsdLux, Sdf, Gf


def clean_dir(path: str):
    p = Path(path)
    if p.exists():
        shutil.rmtree(p, ignore_errors=True)
    p.mkdir(parents=True, exist_ok=True)


def remove_if_exists(stage, path: str):
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        stage.RemovePrim(Sdf.Path(path))


def setup_lighting(stage):
    for path in [
        "/World/CaptureDomeLight",
        "/World/CaptureSunLight",
        "/World/CaptureFillLight",
    ]:
        remove_if_exists(stage, path)

    dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/CaptureDomeLight"))
    dome.CreateIntensityAttr(130.0)
    dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))

    sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/CaptureSunLight"))
    sun.CreateIntensityAttr(170.0)
    sun.CreateAngleAttr(0.85)

    fill = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/CaptureFillLight"))
    fill.CreateIntensityAttr(65.0)
    fill.CreateAngleAttr(1.2)


def print_important_prims(stage):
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
        "/World/UR5e_Right_Real",
        "/World/UR5e_Right_Real/tool0",
        "/World/UR5e_Right_Real/tool0/EndEffectorV0",
        "/World/UR5e_Right_Real/tool0/TreatmentTip",
        "/World/UR5e_Left_Real",
        "/World/UR5e_Left_Real/tool0",
    ]:
        prim = stage.GetPrimAtPath(p)
        print(" ", p, "valid=", prim.IsValid())


def make_camera(view_name: str):
    if view_name == "overview":
        return rep.create.camera(
            position=(1.85, -2.45, 1.55),
            look_at=(0.03, 0.02, 0.88),
            focal_length=30,
        )

    if view_name == "closeup":
        return rep.create.camera(
            position=(1.25, -1.60, 1.18),
            look_at=(0.10, 0.00, 0.92),
            focal_length=42,
        )

    if view_name == "detection":
        return rep.create.camera(
            position=(0.15, -0.04, 2.15),
            look_at=(0.02, 0.00, 0.90),
            focal_length=55,
        )

    if view_name == "right_tool_check":
        return rep.create.camera(
            position=(1.18, -0.95, 1.32),
            look_at=(0.58, 0.62, 0.88),
            focal_length=65,
        )

    if view_name == "wound_top":
        return rep.create.camera(
            position=(0.30, -0.08, 1.70),
            look_at=(0.20, 0.00, 0.96),
            focal_length=75,
        )

    raise ValueError(f"Unknown view name: {view_name}")


def capture_one_view(view_name: str):
    out_dir = os.path.join(OUT_ROOT, view_name)
    clean_dir(out_dir)

    camera = make_camera(view_name)
    render_product = rep.create.render_product(camera, (WIDTH, HEIGHT))

    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(
        output_dir=out_dir,
        rgb=True,
    )
    writer.attach([render_product])

    print(f"[CAPTURE] Rendering view={view_name} to {out_dir}")

    for i in range(FRAMES):
        rep.orchestrator.step()
        simulation_app.update()
        time.sleep(0.03)

    writer.detach()

    for _ in range(10):
        simulation_app.update()

    files = sorted(glob.glob(os.path.join(out_dir, "*")))
    print(f"[CAPTURE] Output files for {view_name}:")
    for f in files:
        print(" -", f)


print("=" * 80)
print("[CAPTURE] Run capture scene")
print("[INFO] CAPTURE_VIEW=" + CAPTURE_VIEW)
print("[INFO] CAPTURE_SCENE_PATH=" + SCENE_PATH)
print("[INFO] CAPTURE_OUT_ROOT=" + OUT_ROOT)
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

print_important_prims(stage)
setup_lighting(stage)

for _ in range(80):
    simulation_app.update()

if CAPTURE_VIEW == "all":
    for view in [
        "overview",
        "closeup",
        "detection",
        "right_tool_check",
        "wound_top",
    ]:
        capture_one_view(view)
else:
    capture_one_view(CAPTURE_VIEW)

print("[CAPTURE] Done.")
simulation_app.close()
