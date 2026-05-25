import json
from pathlib import Path

# 关键：先启动 Isaac Sim，再导入 pxr
try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp

simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting",
})

from pxr import Usd, UsdGeom


ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
OUT_JSON = ROOT / "outputs" / "robot_structure_candidates.json"

RIGHT_ROOT = "/World/UR5e_Right_Real"
LEFT_ROOT = "/World/UR5e_Left_Real"

EE_KEYWORDS = [
    "tool0",
    "tool",
    "flange",
    "ee",
    "end_effector",
    "end",
    "tcp",
    "wrist_3",
    "wrist3",
]

GENERAL_KEYWORDS = [
    "ur5",
    "base",
    "shoulder",
    "upper",
    "forearm",
    "wrist",
    "flange",
    "tool",
    "ee",
    "end",
    "joint",
    "link",
]


def is_under(path, root):
    return path == root or path.startswith(root + "/")


def get_world_bbox_info(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None

    try:
        bbox_cache = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            ["default", "render", "proxy"]
        )
        bound = bbox_cache.ComputeWorldBound(prim)
        box = bound.ComputeAlignedBox()
        min_pt = box.GetMin()
        max_pt = box.GetMax()

        center = [
            float((min_pt[0] + max_pt[0]) / 2.0),
            float((min_pt[1] + max_pt[1]) / 2.0),
            float((min_pt[2] + max_pt[2]) / 2.0),
        ]

        size = [
            float(max_pt[0] - min_pt[0]),
            float(max_pt[1] - min_pt[1]),
            float(max_pt[2] - min_pt[2]),
        ]

        return {
            "center": center,
            "size": size,
            "bbox_min": [float(min_pt[0]), float(min_pt[1]), float(min_pt[2])],
            "bbox_max": [float(max_pt[0]), float(max_pt[1]), float(max_pt[2])],
        }

    except Exception as e:
        return {
            "error": str(e)
        }


print("=" * 100)
print("[INSPECT] Opening scene:", SCENE_PATH)
print("=" * 100)

stage = Usd.Stage.Open(str(SCENE_PATH))
if stage is None:
    raise RuntimeError(f"Failed to open stage: {SCENE_PATH}")

print("\n========== Root children ==========")
for child in stage.GetPrimAtPath("/World").GetChildren():
    print(child.GetPath(), "type=", child.GetTypeName())

print("\n========== UR5 root prims ==========")
for root in [LEFT_ROOT, RIGHT_ROOT]:
    prim = stage.GetPrimAtPath(root)
    print(root, "valid=", prim.IsValid(), "type=", prim.GetTypeName())

print("\n========== All prims under RIGHT arm ==========")
right_count = 0
for prim in stage.Traverse():
    path = str(prim.GetPath())
    if is_under(path, RIGHT_ROOT):
        right_count += 1
        print(path, "type=", prim.GetTypeName(), "schemas=", prim.GetAppliedSchemas())

print("\nTotal right arm prims:", right_count)

print("\n========== All prims under LEFT arm ==========")
left_count = 0
for prim in stage.Traverse():
    path = str(prim.GetPath())
    if is_under(path, LEFT_ROOT):
        left_count += 1
        print(path, "type=", prim.GetTypeName(), "schemas=", prim.GetAppliedSchemas())

print("\nTotal left arm prims:", left_count)

print("\n========== Keyword matched prims ==========")
keyword_matches = []

for prim in stage.Traverse():
    path = str(prim.GetPath())
    lower = path.lower()

    if any(k.lower() in lower for k in GENERAL_KEYWORDS):
        item = {
            "path": path,
            "type": prim.GetTypeName(),
            "schemas": list(prim.GetAppliedSchemas()),
        }
        keyword_matches.append(item)
        print(path, "type=", item["type"], "schemas=", item["schemas"])

print("\nTotal keyword matched prims:", len(keyword_matches))

print("\n========== Joint / articulation / rigid body candidates ==========")
joint_candidates = []

for prim in stage.Traverse():
    path = str(prim.GetPath())
    lower = path.lower()
    type_name = prim.GetTypeName()
    schemas = list(prim.GetAppliedSchemas())

    if (
        "joint" in lower
        or "Joint" in type_name
        or "revolute" in type_name.lower()
        or "RigidBodyAPI" in schemas
        or "ArticulationRootAPI" in schemas
    ):
        item = {
            "path": path,
            "type": type_name,
            "schemas": schemas,
        }
        joint_candidates.append(item)
        print(path, "type=", type_name, "schemas=", schemas)

print("\nTotal joint / physics candidates:", len(joint_candidates))

print("\n========== RIGHT end-effector candidates ==========")
right_ee_candidates = []

for prim in stage.Traverse():
    path = str(prim.GetPath())
    lower = path.lower()

    if is_under(path, RIGHT_ROOT):
        if any(k.lower() in lower for k in EE_KEYWORDS):
            info = get_world_bbox_info(stage, path)
            item = {
                "path": path,
                "type": prim.GetTypeName(),
                "schemas": list(prim.GetAppliedSchemas()),
                "world_bbox_info": info,
            }
            right_ee_candidates.append(item)
            print(path, "type=", item["type"], "bbox=", info)

print("\nTotal RIGHT EE candidates:", len(right_ee_candidates))

print("\n========== LEFT end-effector candidates ==========")
left_ee_candidates = []

for prim in stage.Traverse():
    path = str(prim.GetPath())
    lower = path.lower()

    if is_under(path, LEFT_ROOT):
        if any(k.lower() in lower for k in EE_KEYWORDS):
            info = get_world_bbox_info(stage, path)
            item = {
                "path": path,
                "type": prim.GetTypeName(),
                "schemas": list(prim.GetAppliedSchemas()),
                "world_bbox_info": info,
            }
            left_ee_candidates.append(item)
            print(path, "type=", item["type"], "bbox=", info)

print("\nTotal LEFT EE candidates:", len(left_ee_candidates))

result = {
    "scene_path": str(SCENE_PATH),
    "right_root": RIGHT_ROOT,
    "left_root": LEFT_ROOT,
    "right_ee_candidates": right_ee_candidates,
    "left_ee_candidates": left_ee_candidates,
    "joint_candidates": joint_candidates,
    "keyword_matches_count": len(keyword_matches),
}

OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
with open(OUT_JSON, "w", encoding="utf-8") as f:
    json.dump(result, f, indent=2, ensure_ascii=False)

print("\n========== Output ==========")
print("[OK] Candidate json saved to:", OUT_JSON)
print("[INSPECT] Done.")

simulation_app.close()
