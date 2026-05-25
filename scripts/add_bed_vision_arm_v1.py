# scripts/add_bed_vision_arm_v1.py
# Add a bed-mounted vision / lighting support arm for the floating camera/lamp block.
# Input : outputs/burn_robot_scene_with_ur5e_ee_v0.usda
# Output: outputs/burn_robot_scene_with_vision_arm_v1.usda

import os
from pathlib import Path

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp


INPUT_SCENE = os.environ.get(
    "INPUT_SCENE",
    "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e_ee_v0.usda",
)

OUTPUT_SCENE = os.environ.get(
    "OUTPUT_SCENE",
    "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_with_vision_arm_v1.usda",
)

VISION_ROOT = "/World/BedVisionArmV1"

simulation_app = SimulationApp(
    {
        "headless": True,
        "renderer": "RayTracedLighting",
        "width": 1280,
        "height": 720,
    }
)

import omni.usd
from pxr import UsdGeom, UsdShade, Sdf, Gf, UsdLux


def update_frames(n=60):
    for _ in range(n):
        simulation_app.update()


def remove_prim(stage, path):
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        stage.RemovePrim(path)


def make_material(stage, path, color, roughness=0.45, metallic=0.0, opacity=1.0):
    remove_prim(stage, path)

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")

    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
        Gf.Vec3f(float(color[0]), float(color[1]), float(color[2]))
    )
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))

    if opacity < 1.0:
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))

    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def bind_material(prim, mat):
    UsdShade.MaterialBindingAPI(prim).Bind(mat)


def add_cube(stage, path, center, scale, mat=None):
    """
    Add a cuboid by defining a unit Cube and scaling it.
    center: world xyz
    scale : full size xyz
    """
    remove_prim(stage, path)

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)

    xform = UsdGeom.Xformable(cube.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*center))
    xform.AddScaleOp().Set(Gf.Vec3d(*scale))

    if mat is not None:
        bind_material(cube.GetPrim(), mat)

    return cube.GetPrim()


def add_cylinder_z(stage, path, center, radius, height, mat=None):
    """
    Add vertical cylinder along Z axis.
    """
    remove_prim(stage, path)

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(height))
    cyl.CreateAxisAttr("Z")

    xform = UsdGeom.Xformable(cyl.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*center))

    if mat is not None:
        bind_material(cyl.GetPrim(), mat)

    return cyl.GetPrim()


def add_cylinder_x(stage, path, center, radius, length, mat=None):
    """
    Add horizontal cylinder along X axis.
    USD cylinder default is Z axis, rotate around Y by 90 degrees.
    """
    remove_prim(stage, path)

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(length))
    cyl.CreateAxisAttr("Z")

    xform = UsdGeom.Xformable(cyl.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*center))
    xform.AddRotateYOp().Set(90.0)

    if mat is not None:
        bind_material(cyl.GetPrim(), mat)

    return cyl.GetPrim()


def add_cylinder_y(stage, path, center, radius, length, mat=None):
    """
    Add horizontal cylinder along Y axis.
    USD cylinder default is Z axis, rotate around X by 90 degrees.
    """
    remove_prim(stage, path)

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(length))
    cyl.CreateAxisAttr("Z")

    xform = UsdGeom.Xformable(cyl.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*center))
    xform.AddRotateXOp().Set(90.0)

    if mat is not None:
        bind_material(cyl.GetPrim(), mat)

    return cyl.GetPrim()


def get_bbox_center(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None

    try:
        cache = UsdGeom.BBoxCache(
            UsdGeom.GetStageUpAxis(stage),
            ["default", "render", "proxy"],
            useExtentsHint=True,
        )
        bbox = cache.ComputeWorldBound(prim).ComputeAlignedBox()
        min_pt = bbox.GetMin()
        max_pt = bbox.GetMax()

        center = [
            0.5 * (float(min_pt[0]) + float(max_pt[0])),
            0.5 * (float(min_pt[1]) + float(max_pt[1])),
            0.5 * (float(min_pt[2]) + float(max_pt[2])),
        ]

        size = [
            float(max_pt[0]) - float(min_pt[0]),
            float(max_pt[1]) - float(min_pt[1]),
            float(max_pt[2]) - float(min_pt[2]),
        ]

        if size[0] <= 0 or size[1] <= 0 or size[2] <= 0:
            return None

        return center, size
    except Exception:
        return None


def find_floating_module(stage):
    """
    Try to find the floating white module from your scene.
    Priority:
    1. TreatmentLamp
    2. TopCameraBody
    3. TopCamera
    4. SensorBlock
    """

    candidates = [
        "/World/TreatmentLamp",
        "/World/TopCameraBody",
        "/World/TopCamera",
        "/World/SensorBlock",
        "/World/CameraBody",
    ]

    for path in candidates:
        result = get_bbox_center(stage, path)
        if result is not None:
            center, size = result
            print(f"[FOUND] floating module candidate: {path}")
            print(f"[FOUND] center={center}, size={size}")
            return path, center, size

    print("[WARN] Cannot find existing floating module. Using fallback position.")
    return None, [0.65, 0.25, 1.55], [0.35, 0.18, 0.08]


def add_extra_light(stage):
    remove_prim(stage, "/World/BedVisionArmV1_CaptureLight")

    light = UsdLux.SphereLight.Define(stage, "/World/BedVisionArmV1_CaptureLight")
    light.CreateIntensityAttr(350.0)
    light.CreateRadiusAttr(2.0)

    xform = UsdGeom.Xformable(light.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(0.2, -1.2, 2.4))


def build_vision_arm(stage, module_center, module_size):
    remove_prim(stage, VISION_ROOT)

    root = UsdGeom.Xform.Define(stage, VISION_ROOT)
    root_prim = root.GetPrim()

    # Materials
    metal_mat = make_material(
        stage,
        VISION_ROOT + "/Mat_Arm_Metal",
        color=(0.72, 0.78, 0.82),
        roughness=0.32,
        metallic=0.25,
    )

    dark_mat = make_material(
        stage,
        VISION_ROOT + "/Mat_Dark_Lens",
        color=(0.02, 0.025, 0.03),
        roughness=0.25,
        metallic=0.1,
    )

    white_mat = make_material(
        stage,
        VISION_ROOT + "/Mat_White_Device",
        color=(0.92, 0.94, 0.92),
        roughness=0.45,
        metallic=0.0,
    )

    cyan_mat = make_material(
        stage,
        VISION_ROOT + "/Mat_Cyan_Sensor_Window",
        color=(0.0, 0.75, 0.90),
        roughness=0.15,
        metallic=0.0,
        opacity=0.72,
    )

    blue_mat = make_material(
        stage,
        VISION_ROOT + "/Mat_Blue_Base",
        color=(0.45, 0.82, 0.95),
        roughness=0.45,
        metallic=0.0,
    )

    # -------------------------------------------------------------------------
    # Coordinate strategy
    # -------------------------------------------------------------------------
    # module_center comes from TreatmentLamp / TopCameraBody.
    # We build a supporting arm from the bed head side to this module.
    #
    # If the detected module is too high or too far, the arm still follows it.
    # -------------------------------------------------------------------------
    mx, my, mz = module_center

    bed_z = 0.82

    # Put vertical support slightly behind/right of the floating module.
    # This creates a visible physical connection instead of a floating block.
    post_x = mx + 0.42
    post_y = my + 0.12
    post_z_bottom = bed_z
    post_z_top = max(mz + 0.10, 1.55)

    post_height = post_z_top - post_z_bottom
    post_center_z = 0.5 * (post_z_top + post_z_bottom)

    # Base on the bed/head board
    add_cube(
        stage,
        VISION_ROOT + "/MountingBase",
        center=(post_x, post_y, bed_z - 0.035),
        scale=(0.28, 0.22, 0.07),
        mat=blue_mat,
    )

    # Main vertical post
    add_cylinder_z(
        stage,
        VISION_ROOT + "/VerticalSupportPost",
        center=(post_x, post_y, post_center_z),
        radius=0.025,
        height=post_height,
        mat=metal_mat,
    )

    # Rectangular cover around base
    add_cube(
        stage,
        VISION_ROOT + "/BaseClampBlock",
        center=(post_x, post_y, bed_z + 0.06),
        scale=(0.16, 0.14, 0.12),
        mat=white_mat,
    )

    # Horizontal arm from post to module center
    arm_center_x = 0.5 * (post_x + mx)
    arm_center_y = post_y
    arm_z = post_z_top
    arm_len_x = abs(post_x - mx)

    add_cylinder_x(
        stage,
        VISION_ROOT + "/HorizontalSupportArm_X",
        center=(arm_center_x, arm_center_y, arm_z),
        radius=0.022,
        length=max(arm_len_x, 0.20),
        mat=metal_mat,
    )

    # Short Y connector from arm to module
    conn_center_y = 0.5 * (post_y + my)
    conn_len_y = abs(post_y - my)

    add_cylinder_y(
        stage,
        VISION_ROOT + "/HorizontalSupportArm_Y",
        center=(mx, conn_center_y, arm_z),
        radius=0.020,
        length=max(conn_len_y, 0.12),
        mat=metal_mat,
    )

    # Down connector from arm to module
    down_len = max(arm_z - mz, 0.05)
    add_cylinder_z(
        stage,
        VISION_ROOT + "/DownConnector",
        center=(mx, my, mz + 0.5 * down_len),
        radius=0.018,
        height=down_len,
        mat=metal_mat,
    )

    # Joint blocks
    add_cube(
        stage,
        VISION_ROOT + "/ElbowJointBlock",
        center=(post_x, post_y, arm_z),
        scale=(0.09, 0.09, 0.09),
        mat=white_mat,
    )

    add_cube(
        stage,
        VISION_ROOT + "/DeviceJointBlock",
        center=(mx, my, mz + down_len),
        scale=(0.08, 0.08, 0.06),
        mat=white_mat,
    )

    # Diagonal brace, made by stepped small cubes for visual stability.
    # This avoids complex arbitrary cylinder rotation.
    brace_steps = 8
    for i in range(brace_steps):
        t = (i + 0.5) / brace_steps
        bx = post_x * (1.0 - t) + arm_center_x * t
        by = post_y
        bz = (bed_z + 0.20) * (1.0 - t) + (arm_z - 0.03) * t

        add_cube(
            stage,
            VISION_ROOT + f"/DiagonalBrace_{i:02d}",
            center=(bx, by, bz),
            scale=(0.035, 0.025, 0.055),
            mat=metal_mat,
        )

    # Add a clear visual camera/sensor lens under or near the white module.
    # This helps PPT viewers understand that it is a vision module.
    lens_z = mz - max(module_size[2] * 0.65, 0.06)

    add_cylinder_z(
        stage,
        VISION_ROOT + "/BlackCameraLens",
        center=(mx, my, lens_z),
        radius=0.045,
        height=0.045,
        mat=dark_mat,
    )

    # Cyan detection window below the module
    add_cube(
        stage,
        VISION_ROOT + "/CyanDetectionWindow",
        center=(mx, my, lens_z - 0.035),
        scale=(0.16, 0.11, 0.012),
        mat=cyan_mat,
    )

    # Optional: a slim label plate behind the device, useful in PPT screenshots
    add_cube(
        stage,
        VISION_ROOT + "/SmallDevicePlate",
        center=(mx, my + 0.075, mz),
        scale=(0.20, 0.018, 0.075),
        mat=white_mat,
    )

    print("[BUILD] BedVisionArmV1 created.")
    print(f"[BUILD] module_center={module_center}")
    print(f"[BUILD] post=({post_x:.3f}, {post_y:.3f}, {post_center_z:.3f})")
    print(f"[BUILD] output root={VISION_ROOT}")

    return root_prim


def main():
    input_path = Path(INPUT_SCENE)
    output_path = Path(OUTPUT_SCENE)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    if not input_path.exists():
        raise FileNotFoundError(f"Input scene not found: {input_path}")

    print("=" * 80)
    print("[BedVisionArm V1]")
    print("[INPUT ]", input_path)
    print("[OUTPUT]", output_path)
    print("=" * 80)

    ctx = omni.usd.get_context()
    ctx.open_stage(str(input_path))
    update_frames(240)

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Failed to open USD stage.")

    module_path, module_center, module_size = find_floating_module(stage)

    print("[INFO] floating_module_path =", module_path)
    print("[INFO] module_center =", module_center)
    print("[INFO] module_size =", module_size)

    build_vision_arm(stage, module_center, module_size)
    add_extra_light(stage)

    update_frames(120)

    stage.GetRootLayer().Export(str(output_path))

    print("=" * 80)
    print("[DONE] Saved scene:")
    print(output_path)
    print("=" * 80)


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
