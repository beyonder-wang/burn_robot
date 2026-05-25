import json
import time
import shutil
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
import omni.replicator.core as rep

from pxr import Usd, UsdGeom
from omni.isaac.core import World
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.utils.types import ArticulationAction


ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
CONFIG_PATH = ROOT / "configs" / "robot_config.json"
TASK_PLAN_PATH = ROOT / "outputs" / "task_plan.json"

OUT_DIR = ROOT / "outputs" / "joint_preset_search_v1"
OUT_JSON = ROOT / "outputs" / "joint_preset_search_v1.json"


def get_world_position(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()
    return [float(t[0]), float(t[1]), float(t[2])]


def dist(a, b):
    return float(np.linalg.norm(np.array(a, dtype=np.float32) - np.array(b, dtype=np.float32)))


def apply_pose(world, arm, pose, steps=160):
    pose = np.array(pose, dtype=np.float32)

    action = ArticulationAction(
        joint_positions=pose,
        joint_indices=np.arange(len(pose)),
    )

    for _ in range(steps):
        arm.apply_action(action)
        world.step(render=True)

    return arm.get_joint_positions()


def capture_image(out_dir):
    camera = rep.create.camera(
        position=(1.75, -2.35, 1.45),
        look_at=(0.0, 0.0, 0.90),
        focal_length=28,
    )

    render_product = rep.create.render_product(camera, (1280, 720))

    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(
        output_dir=str(out_dir),
        rgb=True,
    )
    writer.attach([render_product])

    for _ in range(10):
        rep.orchestrator.step()
        simulation_app.update()
        time.sleep(0.03)

    writer.detach()


def main():
    print("=" * 90)
    print("[SEARCH_JOINT_PRESET_V1]")
    print("[Scene]", SCENE_PATH)
    print("=" * 90)

    if OUT_DIR.exists():
        shutil.rmtree(OUT_DIR)
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    task_plan = json.loads(TASK_PLAN_PATH.read_text(encoding="utf-8"))

    right_root = config["right_arm"]["root_path"]
    left_root = config["left_arm"]["root_path"]
    right_tool0 = config["right_arm"]["end_effector_path"]
    left_tool0 = config["left_arm"]["end_effector_path"]

    selected = task_plan["selected_target"]
    target_center = selected["world_center"]

    treat = None
    approach = None

    for wp in task_plan["arm_assignment"]["right_arm"]["waypoints"]:
        if wp["name"] == "approach":
            approach = wp["position"]
        if wp["name"] == "treat":
            treat = wp["position"]

    print("[Target class]", selected["class"])
    print("[Target center]", target_center)
    print("[Approach]", approach)
    print("[Treat]", treat)

    ctx = omni.usd.get_context()
    ctx.open_stage(str(SCENE_PATH))

    for _ in range(180):
        simulation_app.update()

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Stage is None.")

    world = World(stage_units_in_meters=1.0)

    right_arm = Articulation(
        prim_path=right_root,
        name="right_ur5e_search",
    )

    left_arm = Articulation(
        prim_path=left_root,
        name="left_ur5e_search",
    )

    world.scene.add(right_arm)
    world.scene.add(left_arm)

    world.reset()

    for _ in range(80):
        world.step(render=True)

    try:
        right_arm.initialize()
        left_arm.initialize()
    except Exception as e:
        print("[WARN] articulation initialize failed:", repr(e))

    for _ in range(40):
        world.step(render=True)

    # 左臂固定在观察姿态，先不参与治疗动作
    left_observe_pose = [
        -0.35,
        -0.85,
        1.15,
        -1.25,
        -0.55,
        -0.20,
    ]

    print("[INFO] Apply fixed left observe pose")
    apply_pose(world, left_arm, left_observe_pose, steps=180)

    # 右臂候选姿态
    # 主要搜索 shoulder_pan_joint，使右臂从床右侧向创面中心线移动
    right_pose_candidates = [
        [0.35, -0.85, 1.15, -1.25, 0.55, 0.20],
        [0.65, -0.85, 1.15, -1.25, 0.55, 0.20],
        [0.90, -0.85, 1.15, -1.25, 0.55, 0.20],
        [1.10, -0.85, 1.15, -1.25, 0.55, 0.20],
        [1.25, -0.85, 1.15, -1.25, 0.55, 0.20],
        [1.40, -0.85, 1.15, -1.25, 0.55, 0.20],

        [1.00, -0.70, 1.00, -1.20, 0.50, 0.20],
        [1.15, -0.70, 1.00, -1.20, 0.50, 0.20],
        [1.30, -0.70, 1.00, -1.20, 0.50, 0.20],

        [1.00, -1.00, 1.30, -1.35, 0.55, 0.20],
        [1.15, -1.00, 1.30, -1.35, 0.55, 0.20],
        [1.30, -1.00, 1.30, -1.35, 0.55, 0.20],

        [1.00, -1.10, 1.45, -1.45, 0.65, 0.20],
        [1.15, -1.10, 1.45, -1.45, 0.65, 0.20],
        [1.30, -1.10, 1.45, -1.45, 0.65, 0.20],
    ]

    records = []

    for idx, pose in enumerate(right_pose_candidates):
        print()
        print("=" * 70)
        print(f"[TEST] candidate {idx:02d}")
        print("[POSE]", pose)

        final = apply_pose(world, right_arm, pose, steps=180)

        for _ in range(30):
            world.step(render=True)

        tool0_pos = get_world_position(stage, right_tool0)
        left_pos = get_world_position(stage, left_tool0)

        d_center = dist(tool0_pos, target_center)
        d_approach = dist(tool0_pos, approach)
        d_treat = dist(tool0_pos, treat)

        record = {
            "candidate_id": idx,
            "right_pose": [float(x) for x in pose],
            "right_final": [float(x) for x in final],
            "right_tool0_pos": tool0_pos,
            "left_tool0_pos": left_pos,
            "distance_to_target_center": d_center,
            "distance_to_approach": d_approach,
            "distance_to_treat": d_treat,
        }

        records.append(record)

        print("[tool0]", tool0_pos)
        print("[distance_to_treat]", d_treat)

    records_sorted = sorted(records, key=lambda x: x["distance_to_treat"])
    best = records_sorted[0]

    print()
    print("=" * 90)
    print("[BEST]")
    print("candidate_id:", best["candidate_id"])
    print("right_pose:", best["right_pose"])
    print("right_tool0_pos:", best["right_tool0_pos"])
    print("distance_to_treat:", best["distance_to_treat"])
    print("=" * 90)

    print("[INFO] Re-apply best pose for final image")
    apply_pose(world, right_arm, best["right_pose"], steps=220)

    for _ in range(80):
        world.step(render=True)

    capture_image(OUT_DIR)

    result = {
        "scene_path": str(SCENE_PATH),
        "right_root": right_root,
        "left_root": left_root,
        "right_tool0_path": right_tool0,
        "left_tool0_path": left_tool0,
        "target": {
            "class": selected["class"],
            "world_center": target_center,
            "approach": approach,
            "treat": treat,
        },
        "left_observe_pose": left_observe_pose,
        "num_candidates": len(right_pose_candidates),
        "best": best,
        "top_5": records_sorted[:5],
        "all_records": records_sorted,
    }

    OUT_JSON.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")

    print("[OK] Saved JSON:", OUT_JSON)
    print("[OK] Saved images:", OUT_DIR)

    simulation_app.close()


if __name__ == "__main__":
    main()
