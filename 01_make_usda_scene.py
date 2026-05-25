import os
from pathlib import Path

OUT_DIR = Path("/nvme-ssd/wangboyu/burn_robot_mvp/outputs")
OUT_DIR.mkdir(parents=True, exist_ok=True)
SAVE_PATH = OUT_DIR / "burn_robot_scene_basic.usda"

def cube(name, pos, scale, color):
    x, y, z = pos
    sx, sy, sz = scale
    r, g, b = color
    return f'''
        def Cube "{name}"
        {{
            double size = 1
            color3f[] primvars:displayColor = [({r}, {g}, {b})]
            double3 xformOp:translate = ({x}, {y}, {z})
            float3 xformOp:scale = ({sx}, {sy}, {sz})
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
        }}
'''

parts = []

parts.append(cube("Ground", (0, 0, -0.01), (4.0, 3.0, 0.02), (0.45, 0.45, 0.45)))

# Operating bed
bed_top_z = 0.75
parts.append(cube("BedTop", (0.0, 0.0, bed_top_z), (1.80, 0.75, 0.08), (0.90, 0.92, 0.95)))
for i, pos in enumerate([(-0.75, -0.30, 0.37), (-0.75, 0.30, 0.37), (0.75, -0.30, 0.37), (0.75, 0.30, 0.37)], start=1):
    parts.append(cube(f"BedLeg_{i}", pos, (0.06, 0.06, 0.70), (0.45, 0.45, 0.45)))

# Skin and wounds
skin_z = bed_top_z + 0.065
wound_z = skin_z + 0.018
parts.append(cube("SkinPatch", (0.0, 0.0, skin_z), (0.75, 0.35, 0.025), (0.95, 0.72, 0.58)))
parts.append(cube("Wound_Mild", (-0.18, 0.06, wound_z), (0.12, 0.07, 0.006), (1.00, 0.25, 0.22)))
parts.append(cube("Wound_Moderate", (0.08, -0.03, wound_z), (0.15, 0.09, 0.006), (0.70, 0.05, 0.04)))
parts.append(cube("Wound_Severe", (0.23, 0.08, wound_z), (0.13, 0.08, 0.006), (0.13, 0.04, 0.02)))

# Camera body and robot pedestals
parts.append(cube("TopCameraBody", (0.0, 0.0, 2.20), (0.12, 0.08, 0.06), (0.02, 0.02, 0.02)))
parts.append(cube("LeftPedestal", (-0.95, 0.0, 0.38), (0.26, 0.26, 0.76), (0.20, 0.20, 0.22)))
parts.append(cube("RightPedestal", (0.95, 0.0, 0.38), (0.26, 0.26, 0.76), (0.20, 0.20, 0.22)))

# Simple placeholder robots
parts.append(cube("UR_Left_Base", (-0.95, 0.0, 0.88), (0.20, 0.20, 0.08), (0.10, 0.10, 0.12)))
parts.append(cube("UR_Left_Shoulder", (-0.95, 0.0, 1.02), (0.08, 0.08, 0.22), (0.20, 0.50, 0.90)))
parts.append(cube("UR_Left_Arm", (-0.75, 0.0, 1.12), (0.42, 0.06, 0.06), (0.20, 0.50, 0.90)))
parts.append(cube("UR_Left_Forearm", (-0.58, 0.0, 1.00), (0.06, 0.06, 0.28), (0.20, 0.50, 0.90)))
parts.append(cube("UR_Left_Tool", (-0.52, 0.0, 0.88), (0.08, 0.08, 0.12), (0.05, 0.05, 0.05)))

parts.append(cube("UR_Right_Base", (0.95, 0.0, 0.88), (0.20, 0.20, 0.08), (0.10, 0.10, 0.12)))
parts.append(cube("UR_Right_Shoulder", (0.95, 0.0, 1.02), (0.08, 0.08, 0.22), (0.20, 0.50, 0.90)))
parts.append(cube("UR_Right_Arm", (0.75, 0.0, 1.12), (0.42, 0.06, 0.06), (0.20, 0.50, 0.90)))
parts.append(cube("UR_Right_Forearm", (0.58, 0.0, 1.00), (0.06, 0.06, 0.28), (0.20, 0.50, 0.90)))
parts.append(cube("UR_Right_Tool", (0.52, 0.0, 0.88), (0.08, 0.08, 0.12), (0.05, 0.05, 0.05)))

usda = f'''#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "World"
{{
    def DomeLight "DomeLight"
    {{
        float inputs:intensity = 800
    }}

    def DistantLight "KeyLight"
    {{
        float inputs:intensity = 500
        double3 xformOp:translate = (2, -2, 5)
        float3 xformOp:rotateXYZ = (45, 0, 35)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
    }}

    def Camera "TopCamera"
    {{
        float focalLength = 24
        float2 clippingRange = (0.01, 1000)
        double3 xformOp:translate = (0, 0, 2.2)
        float3 xformOp:rotateXYZ = (0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
    }}
{''.join(parts)}
}}
'''

SAVE_PATH.write_text(usda, encoding="utf-8")
print("==========================================")
print("USDA scene build done.")
print("Saved to:")
print(str(SAVE_PATH))
print("==========================================")
