from pathlib import Path
from pxr import Usd, UsdGeom, UsdLux, Gf, Sdf

ROOT = Path(__file__).resolve().parent
OUT_DIR = ROOT / "outputs"
OUT_DIR.mkdir(parents=True, exist_ok=True)

OUT_PATH = OUT_DIR / "burn_robot_scene_basic.usda"


# =========================
# 基础工具函数
# =========================
def set_xform(prim, translate=(0, 0, 0), rotate=(0, 0, 0), scale=(1, 1, 1)):
    xf = UsdGeom.Xformable(prim)
    xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
    xf.AddRotateXYZOp().Set(Gf.Vec3f(*rotate))
    xf.AddScaleOp().Set(Gf.Vec3f(*scale))


def set_color(prim, color):
    gprim = UsdGeom.Gprim(prim)
    gprim.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def add_box(stage, path, size, translate=(0, 0, 0), rotate=(0, 0, 0), color=(0.8, 0.8, 0.8)):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    prim = cube.GetPrim()
    set_xform(prim, translate=translate, rotate=rotate, scale=size)
    set_color(prim, color)
    return prim


def add_cylinder(stage, path, radius, height, translate=(0, 0, 0), rotate=(0, 0, 0), color=(0.8, 0.8, 0.8)):
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(height)
    prim = cyl.GetPrim()
    set_xform(prim, translate=translate, rotate=rotate, scale=(1, 1, 1))
    set_color(prim, color)
    return prim


# =========================
# 场景主函数
# =========================
def build_scene():
    stage = Usd.Stage.CreateNew(str(OUT_PATH))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    world = UsdGeom.Xform.Define(stage, "/World")

    # -------------------------
    # 光照
    # -------------------------
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(250.0)

    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(350.0)
    sun.CreateAngleAttr(0.7)

    # -------------------------
    # 地面
    # -------------------------
    add_box(
        stage,
        "/World/Floor",
        size=(6.0, 6.0, 0.02),
        translate=(0, 0, -0.01),
        color=(0.92, 0.92, 0.92)
    )

    # ============================================================
    # 机器人适配医疗床
    # ============================================================
    bed_root = UsdGeom.Xform.Define(stage, "/World/MedicalBed")

    # 床的大致参数
    board_top_z = 0.82
    board_th = 0.035
    mattress_th = 0.07
    mattress_top_z = board_top_z + mattress_th

    # -------------------------
    # 底座与支撑
    # 中部尽量留空，方便双臂靠近
    # -------------------------
    add_box(
        stage,
        "/World/MedicalBed/BaseFront",
        size=(0.36, 0.36, 0.08),
        translate=(0.78, 0.0, 0.04),
        color=(0.62, 0.64, 0.68)
    )
    add_box(
        stage,
        "/World/MedicalBed/BaseRear",
        size=(0.36, 0.36, 0.08),
        translate=(-0.78, 0.0, 0.04),
        color=(0.62, 0.64, 0.68)
    )

    add_box(
        stage,
        "/World/MedicalBed/ColumnFront",
        size=(0.24, 0.24, 0.62),
        translate=(0.78, 0.0, 0.39),
        color=(0.72, 0.74, 0.78)
    )
    add_box(
        stage,
        "/World/MedicalBed/ColumnRear",
        size=(0.24, 0.24, 0.62),
        translate=(-0.78, 0.0, 0.39),
        color=(0.72, 0.74, 0.78)
    )

    # 床下横向主梁（中央留空感更强）
    add_box(
        stage,
        "/World/MedicalBed/SupportBeam",
        size=(1.38, 0.18, 0.08),
        translate=(0.0, 0.0, board_top_z - 0.12),
        color=(0.74, 0.75, 0.78)
    )

    # -------------------------
    # 分段床板（更像医疗床）
    # -------------------------
    add_box(
        stage,
        "/World/MedicalBed/BoardHead",
        size=(0.46, 0.76, board_th),
        translate=(-0.67, 0.0, board_top_z - board_th / 2),
        rotate=(0, -10, 0),
        color=(0.96, 0.96, 0.97)
    )
    add_box(
        stage,
        "/World/MedicalBed/BoardMid",
        size=(0.92, 0.76, board_th),
        translate=(0.0, 0.0, board_top_z - board_th / 2),
        color=(0.97, 0.97, 0.98)
    )
    add_box(
        stage,
        "/World/MedicalBed/BoardLeg",
        size=(0.52, 0.76, board_th),
        translate=(0.72, 0.0, board_top_z - board_th / 2),
        rotate=(0, 6, 0),
        color=(0.96, 0.96, 0.97)
    )

    # -------------------------
    # 分段床垫
    # -------------------------
    add_box(
        stage,
        "/World/MedicalBed/MattressHead",
        size=(0.42, 0.68, mattress_th),
        translate=(-0.67, 0.0, board_top_z + mattress_th / 2 - 0.005),
        rotate=(0, -10, 0),
        color=(0.80, 0.90, 0.96)
    )
    add_box(
        stage,
        "/World/MedicalBed/MattressMid",
        size=(0.88, 0.68, mattress_th),
        translate=(0.0, 0.0, board_top_z + mattress_th / 2 - 0.005),
        color=(0.82, 0.92, 0.97)
    )
    add_box(
        stage,
        "/World/MedicalBed/MattressLeg",
        size=(0.48, 0.68, mattress_th),
        translate=(0.72, 0.0, board_top_z + mattress_th / 2 - 0.005),
        rotate=(0, 6, 0),
        color=(0.80, 0.90, 0.96)
    )

    # -------------------------
    # 头板 / 脚板
    # -------------------------
    add_box(
        stage,
        "/World/MedicalBed/HeadBoard",
        size=(0.04, 0.72, 0.26),
        translate=(-1.03, 0.0, 0.95),
        color=(0.68, 0.83, 0.92)
    )
    add_box(
        stage,
        "/World/MedicalBed/FootBoard",
        size=(0.04, 0.72, 0.22),
        translate=(1.02, 0.0, 0.90),
        color=(0.68, 0.83, 0.92)
    )

    # -------------------------
    # 左右护栏
    # -------------------------
    rail_color = (0.55, 0.82, 0.95)

    # 左侧护栏
    add_box(stage, "/World/MedicalBed/RailLeft_1_PostA", size=(0.03, 0.03, 0.18), translate=(-0.28, 0.39, 0.98), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailLeft_1_PostB", size=(0.03, 0.03, 0.18), translate=(0.08, 0.39, 0.98), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailLeft_1_Top",   size=(0.40, 0.03, 0.03), translate=(-0.10, 0.39, 1.06), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailLeft_1_Mid",   size=(0.40, 0.03, 0.03), translate=(-0.10, 0.39, 0.98), color=rail_color)

    add_box(stage, "/World/MedicalBed/RailLeft_2_PostA", size=(0.03, 0.03, 0.18), translate=(0.34, 0.39, 0.98), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailLeft_2_PostB", size=(0.03, 0.03, 0.18), translate=(0.70, 0.39, 0.98), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailLeft_2_Top",   size=(0.40, 0.03, 0.03), translate=(0.52, 0.39, 1.06), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailLeft_2_Mid",   size=(0.40, 0.03, 0.03), translate=(0.52, 0.39, 0.98), color=rail_color)

    # 右侧护栏
    add_box(stage, "/World/MedicalBed/RailRight_1_PostA", size=(0.03, 0.03, 0.18), translate=(-0.28, -0.39, 0.98), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailRight_1_PostB", size=(0.03, 0.03, 0.18), translate=(0.08, -0.39, 0.98), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailRight_1_Top",   size=(0.40, 0.03, 0.03), translate=(-0.10, -0.39, 1.06), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailRight_1_Mid",   size=(0.40, 0.03, 0.03), translate=(-0.10, -0.39, 0.98), color=rail_color)

    add_box(stage, "/World/MedicalBed/RailRight_2_PostA", size=(0.03, 0.03, 0.18), translate=(0.34, -0.39, 0.98), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailRight_2_PostB", size=(0.03, 0.03, 0.18), translate=(0.70, -0.39, 0.98), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailRight_2_Top",   size=(0.40, 0.03, 0.03), translate=(0.52, -0.39, 1.06), color=rail_color)
    add_box(stage, "/World/MedicalBed/RailRight_2_Mid",   size=(0.40, 0.03, 0.03), translate=(0.52, -0.39, 0.98), color=rail_color)

    # -------------------------
    # 器械导轨（床两侧）
    # -------------------------
    add_box(
        stage,
        "/World/MedicalBed/AccessoryRailLeft",
        size=(1.40, 0.02, 0.03),
        translate=(0.0, 0.43, 0.86),
        color=(0.72, 0.72, 0.76)
    )
    add_box(
        stage,
        "/World/MedicalBed/AccessoryRailRight",
        size=(1.40, 0.02, 0.03),
        translate=(0.0, -0.43, 0.86),
        color=(0.72, 0.72, 0.76)
    )

    # ============================================================
    # 皮肤区域与烧伤区域（保留后续视觉模块兼容）
    # ============================================================
    skin_z = board_top_z + mattress_th + 0.015

    add_box(
        stage,
        "/World/SkinPatch",
        size=(0.86, 0.26, 0.012),
        translate=(0.0, 0.0, skin_z),
        color=(0.95, 0.86, 0.76)
    )

    add_box(
        stage,
        "/World/Wound_Mild",
        size=(0.12, 0.06, 0.008),
        translate=(-0.20, 0.0, skin_z + 0.010),
        color=(0.97, 0.70, 0.55)
    )

    add_box(
        stage,
        "/World/Wound_Moderate",
        size=(0.12, 0.06, 0.008),
        translate=(0.00, 0.0, skin_z + 0.010),
        color=(0.92, 0.40, 0.30)
    )

    add_box(
        stage,
        "/World/Wound_Severe",
        size=(0.12, 0.06, 0.008),
        translate=(0.20, 0.0, skin_z + 0.010),
        color=(0.62, 0.38, 0.24)
    )

    # ============================================================
    # 机械臂安装底座（给后续 UR5e 参考）
    # 这里保留为简洁底座，后续 01_make_usda_scene.py 引入真实 UR5e
    # ============================================================
    add_box(
        stage,
        "/World/UR5e_Left_Pedestal",
        size=(0.28, 0.28, 0.42),
        translate=(-0.92, 0.78, 0.21),
        color=(0.60, 0.60, 0.64)
    )

    add_box(
        stage,
        "/World/UR5e_Right_Pedestal",
        size=(0.28, 0.28, 0.42),
        translate=(0.92, -0.78, 0.21),
        color=(0.60, 0.60, 0.64)
    )

    # ============================================================
    # 预设相机（可选）
    # ============================================================
    cam = UsdGeom.Camera.Define(stage, "/World/TopCamera")
    set_xform(
        cam.GetPrim(),
        translate=(2.2, -2.8, 2.0),
        rotate=(60.0, 0.0, 35.0),
        scale=(1, 1, 1)
    )

    stage.GetRootLayer().Save()
    print(f"[OK] Scene saved to: {OUT_PATH}")


if __name__ == "__main__":
    build_scene()