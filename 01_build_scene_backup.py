import os
import numpy as np
from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "livestream": 0})

from omni.isaac.core import World
from omni.isaac.core.objects import VisualCuboid
import omni
from pxr import UsdGeom, UsdLux, Gf

def add_box(prim_path, name, position, scale, color):
    return VisualCuboid(
        prim_path=prim_path,
        name=name,
        position=np.array(position, dtype=float),
        scale=np.array(scale, dtype=float),
        size=1.0,
        color=np.array(color, dtype=float),
    )

def set_xform(prim_path, translation, rotation_xyz_deg=(0, 0, 0)):
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    xform = UsdGeom.Xformable(prim)
    try:
        xform.ClearXformOpOrder()
    except Exception:
        pass
    xform.AddTranslateOp().Set(Gf.Vec3d(*translation))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*rotation_xyz_deg))

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
stage = omni.usd.get_context().get_stage()

dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
dome.CreateIntensityAttr(800.0)

key = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
key.CreateIntensityAttr(500.0)
set_xform("/World/KeyLight", [2.0, -2.0, 5.0], [45.0, 0.0, 35.0])

bed_top_z = 0.75
add_box("/World/OperatingBed/BedTop", "bed_top", [0.0, 0.0, bed_top_z], [1.80, 0.75, 0.08], [0.90, 0.92, 0.95])

leg_positions = [[-0.75, -0.30, 0.37], [-0.75, 0.30, 0.37], [0.75, -0.30, 0.37], [0.75, 0.30, 0.37]]
for i, pos in enumerate(leg_positions):
    add_box(f"/World/OperatingBed/Leg_{i + 1}", f"bed_leg_{i + 1}", pos, [0.06, 0.06, 0.70], [0.45, 0.45, 0.45])

skin_z = bed_top_z + 0.065
add_box("/World/Patient/SkinPatch", "skin_patch", [0.0, 0.0, skin_z], [0.75, 0.35, 0.025], [0.95, 0.72, 0.58])

wound_z = skin_z + 0.018
add_box("/World/Wounds/Wound_Mild", "wound_mild", [-0.18, 0.06, wound_z], [0.12, 0.07, 0.006], [1.00, 0.25, 0.22])
add_box("/World/Wounds/Wound_Moderate", "wound_moderate", [0.08, -0.03, wound_z], [0.15, 0.09, 0.006], [0.70, 0.05, 0.04])
add_box("/World/Wounds/Wound_Severe", "wound_severe", [0.23, 0.08, wound_z], [0.13, 0.08, 0.006], [0.13, 0.04, 0.02])

camera_path = "/World/TopCamera"
camera = UsdGeom.Camera.Define(stage, camera_path)
set_xform(camera_path, [0.0, 0.0, 2.20], [0.0, 0.0, 0.0])
camera.CreateFocalLengthAttr(24.0)
camera.CreateClippingRangeAttr(Gf.Vec2f(0.01, 1000.0))

add_box("/World/TopCameraBody", "top_camera_body", [0.0, 0.0, 2.20], [0.12, 0.08, 0.06], [0.02, 0.02, 0.02])

left_base_pos = [-0.95, 0.0, 0.78]
right_base_pos = [0.95, 0.0, 0.78]
add_box("/World/RobotPedestals/LeftPedestal", "left_pedestal", [left_base_pos[0], left_base_pos[1], 0.38], [0.26, 0.26, 0.76], [0.20, 0.20, 0.22])
add_box("/World/RobotPedestals/RightPedestal", "right_pedestal", [right_base_pos[0], right_base_pos[1], 0.38], [0.26, 0.26, 0.76], [0.20, 0.20, 0.22])

for _ in range(60):
    app.update()

output_dir = "/nvme-ssd/wangboyu/burn_robot_mvp/outputs"
os.makedirs(output_dir, exist_ok=True)
save_path = os.path.join(output_dir, "burn_robot_scene_basic.usd")
omni.usd.get_context().save_as_stage(save_path)

print("")
print("===========================================")
print("Basic scene build done.")
print("Saved to:")
print(save_path)
print("==========================================")
print("")

app.close()
