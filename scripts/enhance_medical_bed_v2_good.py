from pathlib import Path
import shutil
from pxr import Usd, UsdGeom, UsdLux, Gf, Sdf

ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
BACKUP_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e_before_medbed_v2.usda"


def set_xform(prim, translate=(0, 0, 0), rotate=(0, 0, 0), scale=(1, 1, 1)):
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
    xf.AddRotateXYZOp().Set(Gf.Vec3f(*rotate))
    xf.AddScaleOp().Set(Gf.Vec3f(*scale))


def set_color(prim, color):
    gprim = UsdGeom.Gprim(prim)
    gprim.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def add_box(stage, path, size, translate, color, rotate=(0, 0, 0)):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    prim = cube.GetPrim()
    set_xform(prim, translate=translate, rotate=rotate, scale=size)
    set_color(prim, color)
    return prim


def remove_if_exists(stage, path):
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        stage.RemovePrim(path)
        print("[REMOVE]", path)


def recolor_if_exists(stage, path, color):
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        set_color(prim, color)
        print("[RECOLOR]", path, color)


print("=" * 80)
print("[MEDBED_V2] Opening:", SCENE_PATH)
print("=" * 80)

if not SCENE_PATH.exists():
    raise FileNotFoundError(SCENE_PATH)

if not BACKUP_PATH.exists():
    shutil.copy2(SCENE_PATH, BACKUP_PATH)
    print("[MEDBED_V2] Backup saved:", BACKUP_PATH)

stage = Usd.Stage.Open(str(SCENE_PATH))
if stage is None:
    raise RuntimeError("Failed to open stage")

old_paths = [
    "/World/MedicalBed",
    "/World/SkinPatch",
    "/World/Wound_Mild",
    "/World/Wound_Moderate",
    "/World/Wound_Severe",
    "/World/ToolTray",
    "/World/MedicalMonitor",
    "/World/TreatmentLamp",
    "/World/BedTop",
    "/World/BedLeg1",
    "/World/BedLeg2",
    "/World/BedLeg3",
    "/World/BedLeg4",
    "/World/TableTop",
    "/World/TableLeg1",
    "/World/TableLeg2",
    "/World/TableLeg3",
    "/World/TableLeg4",
    "/World/SurgicalTable",
    "/World/CaptureDomeLight",
    "/World/CaptureSunLight",
]

for p in old_paths:
    remove_if_exists(stage, p)

recolor_if_exists(stage, "/World/Floor", (0.74, 0.76, 0.78))

UsdGeom.Xform.Define(stage, "/World/MedicalBed")

board_z = 0.82
mattress_z = 0.89
skin_z = 0.975

# =========================
# 医疗床底座与支撑
# =========================
add_box(stage, "/World/MedicalBed/BaseFront", (0.42, 0.42, 0.09), (0.82, 0.0, 0.045), (0.46, 0.48, 0.52))
add_box(stage, "/World/MedicalBed/BaseRear",  (0.42, 0.42, 0.09), (-0.82, 0.0, 0.045), (0.46, 0.48, 0.52))

add_box(stage, "/World/MedicalBed/ColumnFront", (0.24, 0.24, 0.66), (0.82, 0.0, 0.40), (0.58, 0.60, 0.64))
add_box(stage, "/World/MedicalBed/ColumnRear",  (0.24, 0.24, 0.66), (-0.82, 0.0, 0.40), (0.58, 0.60, 0.64))

add_box(stage, "/World/MedicalBed/CenterBeam", (1.55, 0.16, 0.07), (0.0, 0.0, 0.70), (0.52, 0.54, 0.58))

# =========================
# 分段床板
# =========================
add_box(stage, "/World/MedicalBed/BoardHead", (0.48, 0.82, 0.035), (-0.70, 0.0, board_z), (0.86, 0.88, 0.90), rotate=(0, -7, 0))
add_box(stage, "/World/MedicalBed/BoardMid",  (0.92, 0.82, 0.035), (0.00, 0.0, board_z), (0.88, 0.89, 0.91))
add_box(stage, "/World/MedicalBed/BoardLeg",  (0.52, 0.82, 0.035), (0.74, 0.0, board_z), (0.86, 0.88, 0.90), rotate=(0, 5, 0))

# =========================
# 床垫
# =========================
add_box(stage, "/World/MedicalBed/MattressHead", (0.44, 0.70, 0.075), (-0.70, 0.0, mattress_z), (0.62, 0.80, 0.90), rotate=(0, -7, 0))
add_box(stage, "/World/MedicalBed/MattressMid",  (0.88, 0.70, 0.075), (0.00, 0.0, mattress_z), (0.64, 0.82, 0.92))
add_box(stage, "/World/MedicalBed/MattressLeg",  (0.48, 0.70, 0.075), (0.74, 0.0, mattress_z), (0.62, 0.80, 0.90), rotate=(0, 5, 0))

add_box(stage, "/World/MedicalBed/MattressSeam1", (0.012, 0.70, 0.008), (-0.38, 0.0, 0.935), (0.35, 0.50, 0.60))
add_box(stage, "/World/MedicalBed/MattressSeam2", (0.012, 0.70, 0.008), (0.45, 0.0, 0.935), (0.35, 0.50, 0.60))

# =========================
# 床头板 / 床尾板
# =========================
add_box(stage, "/World/MedicalBed/HeadBoard", (0.045, 0.78, 0.30), (-1.08, 0.0, 0.98), (0.44, 0.68, 0.82))
add_box(stage, "/World/MedicalBed/FootBoard", (0.045, 0.78, 0.26), (1.08, 0.0, 0.94), (0.44, 0.68, 0.82))

# =========================
# 左右护栏
# =========================
rail_color = (0.30, 0.68, 0.88)
rail_dark = (0.20, 0.42, 0.56)

for side_name, y in [("Left", 0.42), ("Right", -0.42)]:
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_A_Post1", (0.025, 0.025, 0.20), (-0.42, y, 1.02), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_A_Post2", (0.025, 0.025, 0.20), (-0.05, y, 1.02), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_A_Top",   (0.42, 0.025, 0.032), (-0.235, y, 1.12), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_A_Mid",   (0.42, 0.020, 0.024), (-0.235, y, 1.04), rail_dark)

    add_box(stage, f"/World/MedicalBed/Rail{side_name}_B_Post1", (0.025, 0.025, 0.20), (0.28, y, 1.02), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_B_Post2", (0.025, 0.025, 0.20), (0.70, y, 1.02), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_B_Top",   (0.46, 0.025, 0.032), (0.49, y, 1.12), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_B_Mid",   (0.46, 0.020, 0.024), (0.49, y, 1.04), rail_dark)

add_box(stage, "/World/MedicalBed/AccessoryRailLeft",  (1.50, 0.020, 0.030), (0.0, 0.475, 0.91), (0.46, 0.48, 0.52))
add_box(stage, "/World/MedicalBed/AccessoryRailRight", (1.50, 0.020, 0.030), (0.0, -0.475, 0.91), (0.46, 0.48, 0.52))

# =========================
# 患者皮肤与烧伤区域
# =========================
add_box(stage, "/World/SkinPatch", (0.82, 0.28, 0.014), (0.03, 0.0, skin_z), (0.88, 0.72, 0.60))

add_box(stage, "/World/Wound_Mild",     (0.12, 0.065, 0.010), (-0.22, 0.0, skin_z + 0.014), (1.00, 0.52, 0.40))
add_box(stage, "/World/Wound_Moderate", (0.12, 0.065, 0.010), (0.00, 0.0, skin_z + 0.014), (0.86, 0.20, 0.16))
add_box(stage, "/World/Wound_Severe",   (0.12, 0.065, 0.010), (0.22, 0.0, skin_z + 0.014), (0.34, 0.14, 0.10))

add_box(stage, "/World/Wound_LabelStrip", (0.52, 0.018, 0.006), (0.0, -0.18, skin_z + 0.012), (0.22, 0.22, 0.22))

# =========================
# 器械托盘
# =========================
UsdGeom.Xform.Define(stage, "/World/ToolTray")

add_box(stage, "/World/ToolTray/TrayPlate", (0.38, 0.24, 0.020), (-0.45, -0.62, 0.96), (0.48, 0.51, 0.56))
add_box(stage, "/World/ToolTray/TrayRimFront", (0.40, 0.015, 0.030), (-0.45, -0.745, 0.985), (0.34, 0.36, 0.40))
add_box(stage, "/World/ToolTray/TrayRimBack",  (0.40, 0.015, 0.030), (-0.45, -0.495, 0.985), (0.34, 0.36, 0.40))
add_box(stage, "/World/ToolTray/TraySupport",  (0.030, 0.030, 0.32), (-0.45, -0.62, 0.80), (0.40, 0.42, 0.46))
add_box(stage, "/World/ToolTray/TrayBase",     (0.18, 0.18, 0.035), (-0.45, -0.62, 0.64), (0.36, 0.38, 0.42))

add_box(stage, "/World/ToolTray/MedicineBox",  (0.09, 0.07, 0.035), (-0.55, -0.62, 0.995), (0.10, 0.42, 0.82))
add_box(stage, "/World/ToolTray/DressingPad",  (0.10, 0.07, 0.018), (-0.43, -0.62, 0.992), (0.92, 0.92, 0.82))
add_box(stage, "/World/ToolTray/SprayNozzle",  (0.12, 0.025, 0.025), (-0.30, -0.62, 0.998), (0.20, 0.20, 0.24))

# =========================
# 监护屏
# =========================
UsdGeom.Xform.Define(stage, "/World/MedicalMonitor")

add_box(stage, "/World/MedicalMonitor/Pole",      (0.025, 0.025, 0.70), (-0.95, -0.63, 0.96), (0.32, 0.34, 0.38))
add_box(stage, "/World/MedicalMonitor/Base",      (0.16, 0.16, 0.035), (-0.95, -0.63, 0.61), (0.32, 0.34, 0.38))
add_box(stage, "/World/MedicalMonitor/ScreenBody",(0.25, 0.030, 0.16), (-0.95, -0.63, 1.28), (0.06, 0.07, 0.09))
add_box(stage, "/World/MedicalMonitor/ScreenFace",(0.22, 0.006, 0.13), (-0.95, -0.648, 1.28), (0.03, 0.28, 0.25))

add_box(stage, "/World/MedicalMonitor/Line1", (0.05, 0.004, 0.006), (-0.99, -0.653, 1.28), (0.10, 0.95, 0.55))
add_box(stage, "/World/MedicalMonitor/Line2", (0.04, 0.004, 0.006), (-0.93, -0.653, 1.30), (0.10, 0.95, 0.55))
add_box(stage, "/World/MedicalMonitor/Line3", (0.06, 0.004, 0.006), (-0.87, -0.653, 1.27), (0.10, 0.95, 0.55))

# =========================
# 顶部治疗灯
# =========================
UsdGeom.Xform.Define(stage, "/World/TreatmentLamp")

add_box(stage, "/World/TreatmentLamp/Stand", (0.030, 0.030, 0.80), (0.98, 0.62, 0.98), (0.40, 0.42, 0.46))
add_box(stage, "/World/TreatmentLamp/Arm",   (0.45, 0.030, 0.030), (0.78, 0.48, 1.36), (0.40, 0.42, 0.46), rotate=(0, 0, -25))
add_box(stage, "/World/TreatmentLamp/Head",  (0.18, 0.10, 0.045), (0.52, 0.35, 1.28), (0.86, 0.84, 0.72), rotate=(0, 0, -25))

lamp = UsdLux.RectLight.Define(stage, "/World/TreatmentLamp/Light")
lamp.CreateIntensityAttr(650.0)
lamp.CreateWidthAttr(0.25)
lamp.CreateHeightAttr(0.12)
set_xform(lamp.GetPrim(), translate=(0.52, 0.35, 1.25), rotate=(-55, 0, -25), scale=(1, 1, 1))

# =========================
# 场景灯光
# =========================
remove_if_exists(stage, "/World/DomeLight")
remove_if_exists(stage, "/World/SunLight")

dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
dome.CreateIntensityAttr(160.0)
dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))

sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
sun.CreateIntensityAttr(260.0)
sun.CreateAngleAttr(0.7)

stage.GetRootLayer().Save()

print("=" * 80)
print("[MEDBED_V2] Medical treatment bed has been added to:")
print(SCENE_PATH)
print("[MEDBED_V2] Important prims:")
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
print("[MEDBED_V2] Done.")
print("=" * 80)
