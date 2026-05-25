import json
from pathlib import Path
import numpy as np

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp

simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting",
    "width": 1280,
    "height": 720,
})

import omni.usd
from pxr import Usd, UsdGeom
from omni.isaac.core import World
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.utils.types import ArticulationAction

ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
CONFIG_PATH = ROOT / "configs" / "robot_config.json"
TASK_PLAN_PATH = ROOT / "outputs" / "task_plan.json"
OUT_JSON = ROOT / "outputs" / "joint_preset_eval_v1.json"


def get_world_position(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()
    return [float(t[0]), float(t[1]), float(t[2])]


def dist(a, b):
    return float(np.linalg.norm(np.array(a) - np.array(b)))


def apply_pose(world, arm, pose, steps=240):
    pose = np.array(pose, dtype=np.float32)
    action = ArticulationAction(
        joint_positions=pose,
        joint_indices=np.arange(len(pose))
    )

    for _ in range(steps):
        arm.apply_action(action)
        world.step(render=True)

    return arm.get_joint_positions()


def main():
    print("=" * 80)
    print("[EVALUATE_JOINT_PRESET_V1]")
    print("=" * 80)

    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))

    right_root = config["right_arm"]["root_path"]
    left_root = config["left_arm"]["root_path"]
    right_tool0 = config["right_arm"]["end_effector_path"]
    left_tool0 = config["left_arm"]["end_effector_path"]

    ctx = omni.usd.get_context()
    ctx.open_stage(str(SCENE_PATH))

    for _ in range(180):
        simulation_app.update()

    stage = ctx.get_stage()

    world = World(stage_units_in_meters=1.0)

    right_arm = Articulation(prim_path=right_root, name="right_ur5e_eval")
    left_arm = Articulation(prim_path=left_root, name="left_ur5e_eval")

    world.scene.add(right_arm)
    world.scene.add(left_arm)

    world.reset()

    for _ in range(80):
        world.step(render=True)

    try:
        right_arm.initialize()
        left_arm.initialize()
    except Exception as e:
        print("[WARN] articulation initialize:", repr(e))

    for _ in range(40):
        world.step(render=True)

    right_pose = [
        0.35,
        -0.85,
        1.15,
        -1.25,
        0.55,
        0.20,
    ]

    left_pose = [
        -0.35,
        -0.85,
        1.15,
        -1.25,
        -0.55,
        -0.20,
    ]

    print("[INFO] applying right pose...")
    right_final = apply_pose(world, right_arm, right_pose)

    print("[INFO] applying left pose...")
    left_final = apply_pose(world, left_arm, left_pose)

    for _ in range(80):
        world.step(render=True)

    right_tool0_pos = get_world_position(stage, right_tool0)
    left_tool0_pos = get_world_position(stage, left_tool0)

    print("[INFO] right_tool0_pos:", right_tool0_pos)
    print("[INFO] left_tool0_pos :", left_tool0_pos)

    result = {
        "scene_path": str(SCENE_PATH),
        "right_root": right_root,
        "left_root": left_root,
        "right_tool0_path": right_tool0,
        "left_tool0_path": left_tool0,
        "right_pose": right_pose,
        "left_pose": left_pose,
        "right_final": [float(x) for x in right_final],
        "left_final": [float(x) for x in left_final],
        "right_tool0_pos": right_tool0_pos,
        "left_tool0_pos": left_tool0_pos,
    }

    if TASK_PLAN_PATH.exists():
        task_plan = json.loads(TASK_PLAN_PATH.read_text(encoding="utf-8"))
        selected = task_plan["selected_target"]

        target_center = selected["world_center"]
        approach = task_plan["arm_assignment"]["right_arm"]["waypoints"][0]["position"]

        treat = None
        for wp in task_plan["arm_assignment"]["right_arm"]["waypoints"]:
            if wp["name"] == "treat":
                treat = wp["position"]

        result["target"] = {
            "class": selected["class"],
            "world_center": target_center,
            "approach_position": approach,
            "treat_position": treat,
        }

        result["distances"] = {
            "right_tool0_to_target_center": dist(right_tool0_pos, target_center),
            "right_tool0_to_approach": dist(right_tool0_pos, approach),
            "right_tool0_to_treat": dist(right_tool0_pos, treat),
            "left_tool0_to_target_center": dist(left_tool0_pos, target_center),
        }

        print("[INFO] target class:", selected["class"])
        print("[INFO] target_center:", target_center)
        print("[INFO] approach:", approach)
        print("[INFO] treat:", treat)
        print("[INFO] distances:", result["distances"])

    OUT_JSON.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print("[OK] Saved:", OUT_JSON)

    simulation_app.close()


if __name__ == "__main__":
    main()
