#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Fix Floating Vision Arm V1

Purpose:
- Read outputs/burn_robot_scene_with_vision_arm_v1.usda
- Find floating TopCameraBody / TreatmentLamp
- Add a visible physical support structure:
  vertical post + horizontal beam + drop rod + bracket
- Export outputs/burn_robot_scene_with_vision_arm_v2.usda
"""

import os
from pathlib import Path

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp


simulation_app = SimulationApp(
    {
        "headless": True,
        "renderer": "RayTracedLighting",
        "width": 1280,
        "height": 720,
    }
)

from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf, UsdLux
import omni.usd


INPUT_SCENE = os.environ.get(
    "INPUT_SCENE",
    "/workspace/burn_robot_mvp/outputs/burn_robot_scene_with_vision_arm_v1.usda",
)

OUTPUT_SCENE = os.environ.get(
    "OUTPUT_SCENE",
    "/workspace/burn_robot_mvp/outputs/burn_robot_scene_with_vision_arm_v2.usda",
)

FIX_ROOT = "/World/VisionArmFixV1"


def update_frames(n=60):
    for _ in range(n):
        simulation_app.update()


def remove_prim(stage, path):
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        stage.RemovePrim(path)


def make_material(stage, path, color, roughness=0.35, metallic=0.0):
    remove_prim(stage, path)

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")

    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
        Gf.Vec3f(float(color[0]), float(color[1]), float(color[2]))
    )
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))

    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def bind_material(prim, mat):
    UsdShade.MaterialBindingAPI(prim).Bind(mat)


def add_cube(stage, path, center, scale, mat=None):
    """
    USD cube default size = 2 in many contexts, but CreateSizeAttr(1.0) makes scale easier.
    Here scale means final size in xyz.
    """
    remove_prim(stage, path)

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)

    xform = UsdGeom.Xformable(cube.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(center[0]), float(center[1]), float(center[2])))
    xform.AddScaleOp().Set(Gf.Vec3d(float(scale[0]), float(scale[1]), float(scale[2])))

    if mat is not None:
        bind_material(cube.GetPrim(), mat)

    return cube.GetPrim()


def add_cylinder_z(stage, path, center, radius, height, mat=None):
    remove_prim(stage, path)

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(height))
    cyl.CreateAxisAttr("Z")

    xform = UsdGeom.Xformable(cyl.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(center[0]), float(center[1]), float(center[2])))

    if mat is not None:
        bind_material(cyl.GetPrim(), mat)

    return cyl.GetPrim()


def add_cylinder_x(stage, path, center, radius, length, mat=None):
    remove_prim(stage, path)

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(length))
    cyl.CreateAxisAttr("Z")

    xform = UsdGeom.Xformable(cyl.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(center[0]), float(center[1]), float(center[2])))
    xform.AddRotateYOp().Set(90.0)

    if mat is not None:
        bind_material(cyl.GetPrim(), mat)

    return cyl.GetPrim()


def add_cylinder_y(stage, path, center, radius, length, mat=None):
    remove_prim(stage, path)

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(length))
    cyl.CreateAxisAttr("Z")

    xform = UsdGeom.Xformable(cyl.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(center[0]), float(center[1]), float(center[2])))
    xform.AddRotateXOp().Set(90.0)

    if mat is not None:
        bind_material(cyl.GetPrim(), mat)

    return cyl.GetPrim()


def bbox_center_size(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        return None

    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        ["default", "render", "proxy"],
        useExtentsHint=True,
    )

    bbox = cache.ComputeWorldBound(prim).ComputeAlignedBox()
    mn = bbox.GetMin()
    mx = bbox.GetMax()

    center = [
        0.5 * (float(mn[0]) + float(mx[0])),
        0.5 * (float(mn[1]) + float(mx[1])),
        0.5 * (float(mn[2]) + float(mx[2])),
    ]

    size = [
        max(float(mx[0]) - float(mn[0]), 0.001),
        max(float(mx[1]) - float(mn[1]), 0.001),
        max(float(mx[2]) - float(mn[2]), 0.001),
    ]

    return center, size


def find_module(stage):
    candidates = [
        "/World/TopCameraBody",
        "/World/TreatmentLamp",
        "/World/CameraBody",
        "/World/SensorBlock",
    ]

    for p in candidates:
        result = bbox_center_size(stage, p)
        if result is not None:
            center, size = result
            print(f"[FOUND] module: {p}")
            print(f"[FOUND] center: {center}")
            print(f"[FOUND] size:   {size}")
            return p, center, size

    raise RuntimeError(
        "Cannot find floating module. Tried: "
        + ", ".join(candidates)
    )


def add_extra_light(stage):
    remove_prim(stage, "/World/VisionArmFixV1_ExtraLight")

    light = UsdLux.SphereLight.Define(stage, "/World/VisionArmFixV1_ExtraLight")
    light.CreateIntensityAttr(280.0)
    light.CreateRadiusAttr(2.0)

    xform = UsdGeom.Xformable(light.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(0.2, -1.2, 2.2))


def build_fix_structure(stage, module_center, module_size):
    remove_prim(stage, FIX_ROOT)
    UsdGeom.Xform.Define(stage, FIX_ROOT)

    metal = make_material(
        stage,
        FIX_ROOT + "/Mat_BrushedMetal",
        color=(0.70, 0.75, 0.78),
        roughness=0.28,
        metallic=0.35,
    )

    white = make_material(
        stage,
        FIX_ROOT + "/Mat_WhiteMount",
        color=(0.92, 0.94, 0.94),
        roughness=0.42,
        metallic=0.02,
    )

    blue = make_material(
        stage,
        FIX_ROOT + "/Mat_BlueClamp",
        color=(0.45, 0.82, 0.95),
        roughness=0.45,
        metallic=0.0,
    )

    dark = make_material(
        stage,
        FIX_ROOT + "/Mat_DarkJoint",
        color=(0.05, 0.055, 0.06),
        roughness=0.35,
        metallic=0.2,
    )

    mx, my, mz = module_center
    sx, sy, sz = module_size

    module_top_z = mz + sz * 0.5

    # 这个高度决定横梁在白色模块上方多少
    beam_z = module_top_z + 0.18

    # 这个位置决定立柱在模块旁边多少
    # 侧面图里现在看起来悬空，所以让支撑柱靠近模块右侧
    post_x = mx + 0.38
    post_y = my
    post_bottom_z = max(0.75, module_top_z - 0.75)
    post_top_z = beam_z + 0.08
    post_h = post_top_z - post_bottom_z

    # 1. 模块顶部安装板，直接贴在白色模块上方
    add_cube(
        stage,
        FIX_ROOT + "/CameraTopBracketPlate",
        center=(mx, my, module_top_z + 0.015),
        scale=(max(sx * 0.75, 0.16), max(sy * 0.75, 0.10), 0.03),
        mat=white,
    )

    # 2. 下吊杆，直接从模块顶部连到横梁
    drop_h = beam_z - module_top_z
    add_cylinder_z(
        stage,
        FIX_ROOT + "/VerticalDropRod",
        center=(mx, my, module_top_z + drop_h * 0.5),
        radius=0.025,
        height=drop_h,
        mat=metal,
    )

    # 3. 下吊杆顶部连接块
    add_cube(
        stage,
        FIX_ROOT + "/DropRodTopJoint",
        center=(mx, my, beam_z),
        scale=(0.09, 0.09, 0.06),
        mat=white,
    )

    # 4. 横梁，从立柱连接到模块正上方
    beam_len = abs(post_x - mx)
    beam_center_x = 0.5 * (post_x + mx)

    add_cylinder_x(
        stage,
        FIX_ROOT + "/MainHorizontalBeam",
        center=(beam_center_x, my, beam_z),
        radius=0.028,
        length=max(beam_len, 0.20),
        mat=metal,
    )

    # 5. 立柱
    add_cylinder_z(
        stage,
        FIX_ROOT + "/MainVerticalPost",
        center=(post_x, post_y, post_bottom_z + post_h * 0.5),
        radius=0.035,
        height=post_h,
        mat=metal,
    )

    # 6. 立柱顶部关节
    add_cube(
        stage,
        FIX_ROOT + "/PostTopJoint",
        center=(post_x, post_y, beam_z),
        scale=(0.11, 0.11, 0.08),
        mat=white,
    )

    # 7. 立柱底部固定座
    add_cube(
        stage,
        FIX_ROOT + "/PostMountBase",
        center=(post_x, post_y, post_bottom_z - 0.025),
        scale=(0.22, 0.18, 0.05),
        mat=blue,
    )

    # 8. 加一根斜撑，让结构更像真实机械支架
    # 用小块近似斜撑，避免复杂旋转矩阵
    brace_start = (post_x, post_y, post_bottom_z + 0.16)
    brace_end = (mx + 0.08, my, beam_z - 0.04)

    for i in range(10):
        t = (i + 0.5) / 10.0
        bx = brace_start[0] * (1 - t) + brace_end[0] * t
        by = brace_start[1] * (1 - t) + brace_end[1] * t
        bz = brace_start[2] * (1 - t) + brace_end[2] * t

        add_cube(
            stage,
            FIX_ROOT + f"/DiagonalBrace_{i:02d}",
            center=(bx, by, bz),
            scale=(0.045, 0.030, 0.055),
            mat=metal,
        )

    # 9. 黑色小关节，增强机械感
    add_cube(
        stage,
        FIX_ROOT + "/DarkHingeAtCamera",
        center=(mx, my, module_top_z + 0.075),
        scale=(0.07, 0.07, 0.035),
        mat=dark,
    )

    print("[BUILD] Fixed support structure created.")
    print(f"[BUILD] module top z = {module_top_z:.3f}")
    print(f"[BUILD] beam z       = {beam_z:.3f}")
    print(f"[BUILD] post xyz     = ({post_x:.3f}, {post_y:.3f}, {post_bottom_z:.3f})")


def main():
    input_path = Path(INPUT_SCENE)
    output_path = Path(OUTPUT_SCENE)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    print("=" * 80)
    print("[Fix Floating Vision Arm V1]")
    print("[INPUT ]", input_path)
    print("[OUTPUT]", output_path)
    print("=" * 80)

    if not input_path.exists():
        raise FileNotFoundError(f"Input scene not found: {input_path}")

    ctx = omni.usd.get_context()
    ctx.open_stage(str(input_path))
    update_frames(180)

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Failed to open stage.")

    module_path, module_center, module_size = find_module(stage)

    build_fix_structure(stage, module_center, module_size)
    add_extra_light(stage)

    update_frames(120)

    stage.GetRootLayer().Export(str(output_path))

    print("=" * 80)
    print("[DONE] Exported fixed scene:")
    print(output_path)
    print("=" * 80)


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
