import os
import json
from pathlib import Path

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp

# ============================================================
# End Effector V0 Configuration
# ============================================================

PROJECT_ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")

INPUT_SCENE = str(PROJECT_ROOT / "outputs/burn_robot_scene_with_ur5e.usda")
OUTPUT_SCENE = str(PROJECT_ROOT / "outputs/burn_robot_scene_with_ur5e_ee_v0.usda")
INFO_JSON = str(PROJECT_ROOT / "outputs/end_effector_v0_info.json")

RIGHT_ROOT = "/World/UR5e_Right_Real"
RIGHT_TOOL0 = "/World/UR5e_Right_Real/tool0"

EE_ROOT = RIGHT_TOOL0 + "/EndEffectorV0"
TREATMENT_TIP = RIGHT_TOOL0 + "/TreatmentTip"

# 这个是最关键的参数：
# TreatmentTip 相对 tool0 的局部坐标偏移。
# 初始假设：喷头沿 tool0 的局部 +Z 方向伸出 12 cm。
# 如果后面发现方向不对，只需要改这里，不要乱改 IK 主流程。
TIP_OFFSET_LOCAL = (0.0, 0.0, 0.12)

# 可视化几何尺寸，单位默认是 meter
ADAPTER_RADIUS = 0.045
ADAPTER_HEIGHT = 0.025

BODY_SIZE = (0.065, 0.050, 0.060)
BODY_CENTER = (0.0, 0.0, 0.045)

NOZZLE_RADIUS = 0.012
NOZZLE_LENGTH = 0.100
NOZZLE_CENTER = (0.0, 0.0, 0.090)

SENSOR_SIZE = (0.035, 0.025, 0.022)
SENSOR_CENTER = (0.035, -0.040, 0.055)

TIP_MARKER_RADIUS = 0.012

SAFETY_RING_RADIUS = 0.045
SAFETY_RING_HEIGHT = 0.004
SAFETY_RING_CENTER = TIP_OFFSET_LOCAL

# ============================================================
# Launch Isaac Sim
# ============================================================

simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting",
    "width": 1280,
    "height": 720,
})

import omni.usd
from pxr import Usd, UsdGeom, UsdLux, Sdf, Gf

# ============================================================
# Helper Functions
# ============================================================

def set_xform(prim, translate=(0, 0, 0), rotate=(0, 0, 0), scale=(1, 1, 1)):
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*translate))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*rotate))
    xform.AddScaleOp().Set(Gf.Vec3f(*scale))


def set_display_color(prim, color=(1.0, 1.0, 1.0), opacity=1.0):
    gprim = UsdGeom.Gprim(prim)
    gprim.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    gprim.CreateDisplayOpacityAttr([float(opacity)])


def add_cube(stage, path, size, center, color, opacity=1.0, rotate=(0, 0, 0)):
    cube = UsdGeom.Cube.Define(stage, Sdf.Path(path))
    cube.CreateSizeAttr(1.0)
    prim = cube.GetPrim()
    set_xform(prim, translate=center, rotate=rotate, scale=size)
    set_display_color(prim, color=color, opacity=opacity)
    return prim


def add_cylinder(stage, path, radius, height, center, color, opacity=1.0, axis="Z", rotate=(0, 0, 0)):
    cyl = UsdGeom.Cylinder.Define(stage, Sdf.Path(path))
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(height)
    cyl.CreateAxisAttr(axis)
    prim = cyl.GetPrim()
    set_xform(prim, translate=center, rotate=rotate, scale=(1, 1, 1))
    set_display_color(prim, color=color, opacity=opacity)
    return prim


def add_sphere(stage, path, radius, center, color, opacity=1.0):
    sphere = UsdGeom.Sphere.Define(stage, Sdf.Path(path))
    sphere.CreateRadiusAttr(radius)
    prim = sphere.GetPrim()
    set_xform(prim, translate=center, rotate=(0, 0, 0), scale=(1, 1, 1))
    set_display_color(prim, color=color, opacity=opacity)
    return prim


def get_world_translation(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        return None
    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()
    return [float(t[0]), float(t[1]), float(t[2])]


# ============================================================
# Open Stage
# ============================================================

print("=" * 80)
print("[EE_V0] Opening scene:")
print(INPUT_SCENE)
print("=" * 80)

ctx = omni.usd.get_context()
ctx.open_stage(INPUT_SCENE)

for _ in range(160):
    simulation_app.update()

stage = ctx.get_stage()

if stage is None:
    print("[EE_V0] ERROR: stage is None.")
    simulation_app.close()
    raise SystemExit(1)

right_root_prim = stage.GetPrimAtPath(RIGHT_ROOT)
tool0_prim = stage.GetPrimAtPath(RIGHT_TOOL0)

print("[EE_V0] Right root valid:", right_root_prim.IsValid())
print("[EE_V0] Right tool0 valid:", tool0_prim.IsValid())

if not right_root_prim.IsValid():
    print("[EE_V0] ERROR: right arm root not found:", RIGHT_ROOT)
    simulation_app.close()
    raise SystemExit(1)

if not tool0_prim.IsValid():
    print("[EE_V0] ERROR: right tool0 not found:", RIGHT_TOOL0)
    simulation_app.close()
    raise SystemExit(1)

# ============================================================
# Remove old V0 module if it exists
# ============================================================

for old_path in [EE_ROOT, TREATMENT_TIP]:
    old_prim = stage.GetPrimAtPath(old_path)
    if old_prim and old_prim.IsValid():
        print("[EE_V0] Removing old prim:", old_path)
        stage.RemovePrim(Sdf.Path(old_path))

for _ in range(20):
    simulation_app.update()

# ============================================================
# Build End Effector V0 under tool0
# ============================================================

print("[EE_V0] Creating module under:", RIGHT_TOOL0)

ee_root = UsdGeom.Xform.Define(stage, Sdf.Path(EE_ROOT)).GetPrim()
set_xform(ee_root, translate=(0, 0, 0), rotate=(0, 0, 0), scale=(1, 1, 1))

# 1. 法兰适配盘
add_cylinder(
    stage,
    EE_ROOT + "/FlangeAdapter",
    radius=ADAPTER_RADIUS,
    height=ADAPTER_HEIGHT,
    center=(0.0, 0.0, 0.012),
    color=(0.80, 0.82, 0.84),
    opacity=1.0,
    axis="Z"
)

# 2. 治疗头主体
add_cube(
    stage,
    EE_ROOT + "/TreatmentBody",
    size=BODY_SIZE,
    center=BODY_CENTER,
    color=(0.82, 0.92, 0.96),
    opacity=1.0
)

# 3. 喷头主体，沿 tool0 局部 Z 方向伸出
add_cylinder(
    stage,
    EE_ROOT + "/TreatmentNozzle",
    radius=NOZZLE_RADIUS,
    height=NOZZLE_LENGTH,
    center=NOZZLE_CENTER,
    color=(0.08, 0.08, 0.08),
    opacity=1.0,
    axis="Z"
)

# 4. 传感器占位块
add_cube(
    stage,
    EE_ROOT + "/SensorBlock",
    size=SENSOR_SIZE,
    center=SENSOR_CENTER,
    color=(0.04, 0.55, 0.55),
    opacity=1.0
)

# 5. 安全距离环，先用半透明薄圆盘表示
add_cylinder(
    stage,
    EE_ROOT + "/SafetyClearanceDisk",
    radius=SAFETY_RING_RADIUS,
    height=SAFETY_RING_HEIGHT,
    center=SAFETY_RING_CENTER,
    color=(0.10, 0.80, 1.00),
    opacity=0.35,
    axis="Z"
)

# 6. TreatmentTip：真正用于 IK / 轨迹规划的虚拟治疗点
tip_xform = UsdGeom.Xform.Define(stage, Sdf.Path(TREATMENT_TIP)).GetPrim()
set_xform(tip_xform, translate=TIP_OFFSET_LOCAL, rotate=(0, 0, 0), scale=(1, 1, 1))

# 7. 小球标记 TreatmentTip，方便截图确认
add_sphere(
    stage,
    EE_ROOT + "/TreatmentTipMarker",
    radius=TIP_MARKER_RADIUS,
    center=TIP_OFFSET_LOCAL,
    color=(1.0, 0.9, 0.0),
    opacity=1.0
)

# 8. 加几个小螺钉标记，表示法兰连接
for i, (x, y) in enumerate([
    (0.028, 0.028),
    (-0.028, 0.028),
    (0.028, -0.028),
    (-0.028, -0.028),
]):
    add_cylinder(
        stage,
        EE_ROOT + f"/AdapterBolt_{i+1}",
        radius=0.004,
        height=0.006,
        center=(x, y, 0.028),
        color=(0.15, 0.15, 0.15),
        opacity=1.0,
        axis="Z"
    )

# ============================================================
# Add / adjust light for checking
# ============================================================

if not stage.GetPrimAtPath("/World/EEV0_CheckLight").IsValid():
    light = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/EEV0_CheckLight"))
    light.CreateIntensityAttr(180.0)
    light.CreateAngleAttr(0.8)

# ============================================================
# Validate and save
# ============================================================

for _ in range(80):
    simulation_app.update()

tool0_world = get_world_translation(stage, RIGHT_TOOL0)
tip_world = get_world_translation(stage, TREATMENT_TIP)
ee_root_world = get_world_translation(stage, EE_ROOT)

info = {
    "status": "success_end_effector_v0_created",
    "input_scene": INPUT_SCENE,
    "output_scene": OUTPUT_SCENE,
    "right_root": RIGHT_ROOT,
    "right_tool0": RIGHT_TOOL0,
    "ee_root": EE_ROOT,
    "treatment_tip": TREATMENT_TIP,
    "tip_offset_local": list(TIP_OFFSET_LOCAL),
    "world_positions": {
        "right_tool0": tool0_world,
        "ee_root": ee_root_world,
        "treatment_tip": tip_world,
    },
    "notes": [
        "EndEffectorV0 is visual-only for V0.",
        "No collision is added yet, to avoid disturbing articulation control.",
        "Future IK should optimize TreatmentTip instead of tool0."
    ]
}

Path(INFO_JSON).write_text(json.dumps(info, indent=2), encoding="utf-8")

print("=" * 80)
print("[EE_V0] Created successfully.")
print("[EE_V0] EE root:", EE_ROOT)
print("[EE_V0] TreatmentTip:", TREATMENT_TIP)
print("[EE_V0] tool0 world:", tool0_world)
print("[EE_V0] tip world:", tip_world)
print("[EE_V0] Info saved:", INFO_JSON)
print("=" * 80)

stage.GetRootLayer().Export(OUTPUT_SCENE)

print("[EE_V0] Scene exported to:")
print(OUTPUT_SCENE)

simulation_app.close()
