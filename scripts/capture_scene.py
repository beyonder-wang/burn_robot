import os
import glob
import time
import shutil
from pathlib import Path

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp


# =============================================================================
# Config
# =============================================================================

DEFAULT_SCENE_PATH = "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e.usda"
DEFAULT_OUT_ROOT = "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/scene_check"

SCENE_PATH = os.environ.get("CAPTURE_SCENE_PATH", DEFAULT_SCENE_PATH)
OUT_ROOT = os.environ.get("CAPTURE_OUT_ROOT", DEFAULT_OUT_ROOT)
CAPTURE_VIEW = os.environ.get("CAPTURE_VIEW", "overview").strip()

WIDTH = int(os.environ.get("CAPTURE_WIDTH", "1280"))
HEIGHT = int(os.environ.get("CAPTURE_HEIGHT", "720"))
NUM_FRAMES = int(os.environ.get("CAPTURE_NUM_FRAMES", "12"))

VALID_VIEWS = {
    "all",
    "bed_all",

    # General views
    "overview",
    "closeup",
    "detection",
    "wound_top",

    # Bed presentation views
    "bed_front",
    "bed_side",
    "bed_top",
    "bed_front_wide",
    "bed_side_wide",
    "bed_top_wide",

    # Right arm end-effector views
    "right_tool_check",
    "right_tool_outer",
    "right_tool_top",
    "right_tool_side",
}


# =============================================================================
# Validation
# =============================================================================

if CAPTURE_VIEW not in VALID_VIEWS:
    raise ValueError(
        f"[CAPTURE] Invalid CAPTURE_VIEW={CAPTURE_VIEW}. "
        f"Valid options are: {sorted(VALID_VIEWS)}"
    )

SCENE_PATH = str(Path(SCENE_PATH))
OUT_ROOT = str(Path(OUT_ROOT))

print("=" * 80)
print("[INFO] Capture scene")
print("[INFO] CAPTURE_VIEW=", CAPTURE_VIEW)
print("[INFO] CAPTURE_SCENE_PATH=", SCENE_PATH)
print("[INFO] CAPTURE_OUT_ROOT=", OUT_ROOT)
print("[INFO] resolution=", WIDTH, "x", HEIGHT)
print("[INFO] num_frames=", NUM_FRAMES)
print("=" * 80)


# =============================================================================
# Start Isaac Sim
# =============================================================================

simulation_app = SimulationApp(
    {
        "headless": True,
        "renderer": "RayTracedLighting",
        "width": WIDTH,
        "height": HEIGHT,
    }
)

import omni.usd
import omni.replicator.core as rep
from pxr import UsdLux, Sdf, Gf, UsdGeom


# =============================================================================
# Helpers
# =============================================================================

def wait_frames(n: int = 60):
    for _ in range(n):
        simulation_app.update()


def remove_if_exists(stage, path: str):
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        stage.RemovePrim(path)


def add_capture_lights(stage):
    """
    Add stable capture-only lights.
    These lights are independent from scene lights.
    """

    remove_if_exists(stage, "/World/CaptureDomeLight")
    remove_if_exists(stage, "/World/CaptureSunLight")
    remove_if_exists(stage, "/World/CaptureFillLight")

    dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/CaptureDomeLight"))
    dome.CreateIntensityAttr(180.0)
    dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))

    sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/CaptureSunLight"))
    sun.CreateIntensityAttr(200.0)
    sun.CreateAngleAttr(0.8)

    fill = UsdLux.SphereLight.Define(stage, Sdf.Path("/World/CaptureFillLight"))
    fill.CreateIntensityAttr(700.0)
    fill.CreateRadiusAttr(2.5)

    fill_prim = stage.GetPrimAtPath("/World/CaptureFillLight")
    xformable = UsdGeom.Xformable(fill_prim)
    xformable.AddTranslateOp().Set(Gf.Vec3d(0.0, -2.0, 3.0))


def make_camera(view_name: str):
    """
    Camera definitions.

    General:
    - overview: report/demo screenshot
    - closeup: visual explanation
    - detection: burn wound detection
    - wound_top: close top-down wound view

    Bed:
    - bed_front: front view of the whole surgical bed
    - bed_side: side view of the whole surgical bed
    - bed_top: top view of the whole surgical bed
    - *_wide: wider versions for PPT

    Right tool:
    - right_tool_*: end-effector checking views
    """

    # -------------------------------------------------------------------------
    # General views
    # -------------------------------------------------------------------------
    if view_name == "overview":
        return rep.create.camera(
            position=(1.65, -2.25, 1.55),
            look_at=(0.02, 0.0, 0.88),
            focal_length=30,
        )

    if view_name == "closeup":
        return rep.create.camera(
            position=(1.20, -1.20, 1.25),
            look_at=(0.12, 0.20, 0.86),
            focal_length=48,
        )

    if view_name == "detection":
        return rep.create.camera(
            position=(0.18, 0.00, 2.20),
            look_at=(0.02, 0.00, 0.88),
            focal_length=70,
        )

    if view_name == "wound_top":
        return rep.create.camera(
            position=(0.22, 0.00, 1.80),
            look_at=(0.22, 0.00, 0.89),
            focal_length=95,
        )

    # -------------------------------------------------------------------------
    # Whole surgical bed views for PPT
    # -------------------------------------------------------------------------

    # Front view:
    # Good for showing the whole bed layout from the front.
    if view_name == "bed_front":
        return rep.create.camera(
            position=(0.55, -2.00, 1.35),
            look_at=(0.55, 0.10, 0.95),
            focal_length=28,
        )

    # Side view:
    # Good for showing bed + robot relationship.
    if view_name == "bed_side":
        return rep.create.camera(
            position=(2.30, 0.10, 1.35),
            look_at=(0.55, 0.10, 0.95),
            focal_length=28,
        )

    # Top view:
    # Good for showing wound patch distribution and coordinate mapping.
    if view_name == "bed_top":
        return rep.create.camera(
            position=(0.55, 0.10, 3.10),
            look_at=(0.55, 0.10, 0.90),
            focal_length=32,
        )

    # Wider front view:
    # Use this if bed_front cuts off the bed or robot.
    if view_name == "bed_front_wide":
        return rep.create.camera(
            position=(0.55, -2.75, 1.55),
            look_at=(0.55, 0.10, 0.95),
            focal_length=24,
        )

    # Wider side view:
    # Use this if bed_side is too close.
    if view_name == "bed_side_wide":
        return rep.create.camera(
            position=(3.00, 0.10, 1.55),
            look_at=(0.55, 0.10, 0.95),
            focal_length=24,
        )

    # Wider top view:
    # Use this if bed_top does not include the whole surgical bed.
    if view_name == "bed_top_wide":
        return rep.create.camera(
            position=(0.55, 0.10, 3.80),
            look_at=(0.55, 0.10, 0.90),
            focal_length=28,
        )

    # -------------------------------------------------------------------------
    # Right arm end-effector check views
    # -------------------------------------------------------------------------

    # Higher and more outside than old version, avoids being blocked by rail.
    if view_name == "right_tool_check":
        return rep.create.camera(
            position=(1.55, -0.35, 1.75),
            look_at=(0.62, 0.80, 0.88),
            focal_length=58,
        )

    # Best view to check whether EndEffectorV0 is attached to tool0.
    if view_name == "right_tool_outer":
        return rep.create.camera(
            position=(1.75, 1.55, 1.35),
            look_at=(0.66, 0.80, 0.86),
            focal_length=65,
        )

    # Top-down view to check TreatmentTip relative to wound patches.
    if view_name == "right_tool_top":
        return rep.create.camera(
            position=(0.70, 0.82, 1.95),
            look_at=(0.62, 0.80, 0.84),
            focal_length=78,
        )

    # Side view to check nozzle direction and whether it penetrates geometry.
    if view_name == "right_tool_side":
        return rep.create.camera(
            position=(0.20, 1.85, 1.20),
            look_at=(0.62, 0.80, 0.86),
            focal_length=72,
        )

    raise ValueError(f"[CAPTURE] Unknown view_name={view_name}")


def clean_output_dir(path: str):
    p = Path(path)
    if p.exists():
        shutil.rmtree(p)
    p.mkdir(parents=True, exist_ok=True)


def capture_one_view(view_name: str, stage):
    out_dir = os.path.join(OUT_ROOT, view_name)
    clean_output_dir(out_dir)

    print("=" * 80)
    print(f"[CAPTURE] view={view_name}")
    print(f"[CAPTURE] out_dir={out_dir}")
    print("=" * 80)

    camera = make_camera(view_name)
    render_product = rep.create.render_product(camera, (WIDTH, HEIGHT))

    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(
        output_dir=out_dir,
        rgb=True,
    )
    writer.attach([render_product])

    wait_frames(50)

    for i in range(NUM_FRAMES):
        rep.orchestrator.step()
        simulation_app.update()
        time.sleep(0.03)

        if i in {0, NUM_FRAMES - 1}:
            print(f"[CAPTURE] step {i + 1}/{NUM_FRAMES}")

    writer.detach()
    wait_frames(10)

    files = sorted(glob.glob(os.path.join(out_dir, "*")))
    print(f"[CAPTURE] files for {view_name}:")
    for f in files:
        print(" -", f)

    return files


def print_important_prims(stage):
    print("[CAPTURE] Important prims:")

    important_prims = [
        "/World",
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
    ]

    for p in important_prims:
        prim = stage.GetPrimAtPath(p)
        print(" ", p, "valid=", prim.IsValid())


def get_views_to_capture(capture_view: str):
    if capture_view == "bed_all":
        return [
            "bed_front",
            "bed_side",
            "bed_top",
            "bed_front_wide",
            "bed_side_wide",
            "bed_top_wide",
        ]

    if capture_view == "all":
        return [
            "overview",
            "closeup",
            "detection",
            "wound_top",
            "bed_front",
            "bed_side",
            "bed_top",
            "bed_front_wide",
            "bed_side_wide",
            "bed_top_wide",
            "right_tool_check",
            "right_tool_outer",
            "right_tool_top",
            "right_tool_side",
        ]

    return [capture_view]


# =============================================================================
# Main
# =============================================================================

try:
    ctx = omni.usd.get_context()

    print("=" * 80)
    print("[CAPTURE] Opening scene:", SCENE_PATH)
    print("=" * 80)

    ctx.open_stage(SCENE_PATH)
    wait_frames(240)

    stage = ctx.get_stage()
    print("[CAPTURE] Stage:", stage)

    if stage is None:
        print("[CAPTURE] ERROR: stage is None.")
        raise SystemExit(1)

    print_important_prims(stage)

    add_capture_lights(stage)
    wait_frames(120)

    views = get_views_to_capture(CAPTURE_VIEW)

    print("=" * 80)
    print("[CAPTURE] Views to capture:")
    for v in views:
        print(" -", v)
    print("=" * 80)

    all_files = []
    for view in views:
        all_files.extend(capture_one_view(view, stage))

    print("=" * 80)
    print("[CAPTURE] Done.")
    print("[CAPTURE] Total files:", len(all_files))
    print("[CAPTURE] Output root:", OUT_ROOT)
    print("=" * 80)

finally:
    simulation_app.close()