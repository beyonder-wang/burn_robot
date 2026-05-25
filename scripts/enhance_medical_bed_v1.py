from pathlib import Path
import shutil
from pxr import Usd, UsdGeom, UsdLux, Gf, Sdf

ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
BACKUP_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e_before_medbed.usda"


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


print("=" * 80)
print("[MEDBED] Opening:", SCENE_PATH)
print("=" * 80)

if not SCENE_PATH.exists():
    raise FileNotFoundError(SCENE_PATH)

if not BACKUP_PATH.exists():
    shutil.copy2(SCENE_PATH, BACKUP_PATH)
    print("[MEDBED] Backup saved:", BACKUP_PATH)

stage = Usd.Stage.Open(str(SCENE_PATH))
if stage is None:
    raise RuntimeError("Failed to open stage")

# 删除旧的普通床/桌子结构和旧伤口块
old_paths = [
    "/World/MedicalBed",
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
    "/World/SkinPatch",
    "/World/Wound_Mild",
    "/World/Wound_Moderate",
    "/World/Wound_Severe",
]

for p in old_paths:
    remove_if_exists(stage, p)

UsdGeom.Xform.Define(stage, "/World/MedicalBed")

# 医疗床高度参数
board_top_z = 0.82
board_th = 0.035
mattress_th = 0.075
skin_z = board_top_z + mattress_th + 0.018

# =========================
# 医疗床底座：中部留空，方便双机械臂靠近
# =========================
add_box(stage, "/World/MedicalBed/BaseFront", (0.38, 0.38, 0.08), (0.80, 0.0, 0.04), (0.58, 0.60, 0.64))
add_box(stage, "/World/MedicalBed/BaseRear",  (0.38, 0.38, 0.08), (-0.80, 0.0, 0.04), (0.58, 0.60, 0.64))

add_box(stage, "/World/MedicalBed/ColumnFront", (0.24, 0.24, 0.62), (0.80, 0.0, 0.39), (0.70, 0.72, 0.76))
add_box(stage, "/World/MedicalBed/ColumnRear",  (0.24, 0.24, 0.62), (-0.80, 0.0, 0.39), (0.70, 0.72, 0.76))

add_box(stage, "/World/MedicalBed/CenterBeam", (1.45, 0.16, 0.07), (0.0, 0.0, board_top_z - 0.12), (0.70, 0.72, 0.76))

# =========================
# 分段床板
# =========================
add_box(stage, "/World/MedicalBed/BoardHead", (0.48, 0.78, board_th), (-0.68, 0.0, board_top_z), (0.96, 0.96, 0.97), rotate=(0, -7, 0))
add_box(stage, "/World/MedicalBed/BoardMid",  (0.90, 0.78, board_th), (0.00, 0.0, board_top_z), (0.98, 0.98, 0.99))
add_box(stage, "/World/MedicalBed/BoardLeg",  (0.52, 0.78, board_th), (0.72, 0.0, board_top_z), (0.96, 0.96, 0.97), rotate=(0, 5, 0))

# =========================
# 床垫
# =========================
add_box(stage, "/World/MedicalBed/MattressHead", (0.44, 0.68, mattress_th), (-0.68, 0.0, board_top_z + 0.055), (0.78, 0.90, 0.96), rotate=(0, -7, 0))
add_box(stage, "/World/MedicalBed/MattressMid",  (0.86, 0.68, mattress_th), (0.00, 0.0, board_top_z + 0.055), (0.80, 0.92, 0.97))
add_box(stage, "/World/MedicalBed/MattressLeg",  (0.48, 0.68, mattress_th), (0.72, 0.0, board_top_z + 0.055), (0.78, 0.90, 0.96), rotate=(0, 5, 0))

# =========================
# 头板 / 脚板
# =========================
add_box(stage, "/World/MedicalBed/HeadBoard", (0.04, 0.72, 0.26), (-1.05, 0.0, 0.96), (0.62, 0.82, 0.94))
add_box(stage, "/World/MedicalBed/FootBoard", (0.04, 0.72, 0.22), (1.05, 0.0, 0.92), (0.62, 0.82, 0.94))

# =========================
# 左右护栏
# =========================
rail_color = (0.50, 0.82, 0.96)

for side_name, y in [("Left", 0.405), ("Right", -0.405)]:
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_A_Post1", (0.025, 0.025, 0.18), (-0.35, y, 1.00), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_A_Post2", (0.025, 0.025, 0.18), (0.05, y, 1.00), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_A_Top",   (0.43, 0.025, 0.03), (-0.15, y, 1.08), rail_color)

    add_box(stage, f"/World/MedicalBed/Rail{side_name}_B_Post1", (0.025, 0.025, 0.18), (0.35, y, 1.00), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_B_Post2", (0.025, 0.025, 0.18), (0.75, y, 1.00), rail_color)
    add_box(stage, f"/World/MedicalBed/Rail{side_name}_B_Top",   (0.43, 0.025, 0.03), (0.55, y, 1.08), rail_color)

# 器械导轨
add_box(stage, "/World/MedicalBed/AccessoryRailLeft",  (1.45, 0.02, 0.025), (0.0, 0.455, 0.90), (0.65, 0.66, 0.70))
add_box(stage, "/World/MedicalBed/AccessoryRailRight", (1.45, 0.02, 0.025), (0.0, -0.455, 0.90), (0.65, 0.66, 0.70))

# 小型器械托盘
add_box(stage, "/World/MedicalBed/InstrumentTray", (0.28, 0.18, 0.018), (-0.42, -0.50, 0.94), (0.76, 0.78, 0.82))
add_box(stage, "/World/MedicalBed/TraySupport",    (0.025, 0.025, 0.22), (-0.42, -0.50, 0.82), (0.55, 0.56, 0.60))

# =========================
# 皮肤与烧伤区域
# =========================
add_box(stage, "/World/SkinPatch", (0.82, 0.26, 0.012), (0.0, 0.0, skin_z), (0.94, 0.84, 0.74))

add_box(stage, "/World/Wound_Mild",     (0.12, 0.06, 0.008), (-0.22, 0.0, skin_z + 0.012), (0.98, 0.68, 0.52))
add_box(stage, "/World/Wound_Moderate", (0.12, 0.06, 0.008), (0.00, 0.0, skin_z + 0.012), (0.90, 0.36, 0.27))
add_box(stage, "/World/Wound_Severe",   (0.12, 0.06, 0.008), (0.22, 0.0, skin_z + 0.012), (0.58, 0.33, 0.22))

# =========================
# 灯光稍微柔和一点
# =========================
if not stage.GetPrimAtPath("/World/DomeLight").IsValid():
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(250.0)

# 保存
stage.GetRootLayer().Save()

print("=" * 80)
print("[MEDBED] Medical bed has been added to:")
print(SCENE_PATH)
print("[MEDBED] Done.")
print("=" * 80)