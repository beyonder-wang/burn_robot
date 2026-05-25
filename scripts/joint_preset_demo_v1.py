import json
import time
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

from omni.isaac.core import World
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.utils.types import ArticulationAction


ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
CONFIG_PATH = ROOT / "configs" / "robot_config.json"

OUT_DIR = ROOT / "outputs" / "joint_preset_demo_v1"
OUT_JSON = ROOT / "outputs" / "joint_preset_demo_v1.json"


def to_list(x):
    return [float(v) for v in x]


def apply_pose(world, arm, target_positions, steps=220):
    target_positions = np.array(target_positions, dtype=np.float32)
    joint_indices = np.arange(len(target_positions))

    action = ArticulationAction(
        joint_positions=target_positions,
        joint_indices=joint_indices,
    )

    for _ in range(steps):
        arm.apply_action(action)
        world.step(render=True)

    return arm.get_joint_positions()


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    print("=" * 90)
    print("[JOINT_PRESET_DEMO_V1]")
    print("[Scene]", SCENE_PATH)
    print("[Config]", CONFIG_PATH)
    print("=" * 90)

    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))

    right_root = config["right_arm"]["root_path"]
    left_root = config["left_arm"]["root_path"]

    ctx = omni.usd.get_context()
    ctx.open_stage(str(SCENE_PATH))

    for _ in range(180):
        simulation_app.update()

    world = World(stage_units_in_meters=1.0)

    right_arm = Articulation(
        prim_path=right_root,
        name="right_ur5e",
    )

    left_arm = Articulation(
        prim_path=left_root,
        name="left_ur5e",
    )

    world.scene.add(right_arm)
    world.scene.add(left_arm)

    world.reset()

    for _ in range(80):
        world.step(render=True)

    try:
        right_arm.initialize()
    except Exception as e:
        print("[WARN] right initialize failed:", repr(e))

    try:
        left_arm.initialize()
    except Exception as e:
        print("[WARN] left initialize failed:", repr(e))

    for _ in range(40):
        world.step(render=True)

    print("[INFO] right dof:", right_arm.dof_names)
    print("[INFO] left dof :", left_arm.dof_names)

    right_initial = right_arm.get_joint_positions()
    left_initial = left_arm.get_joint_positions()

    print("[INFO] right initial:", right_initial)
    print("[INFO] left initial :", left_initial)

    # ============================================================
    # 安全预设姿态 V1
    # 单位：弧度
    # 目的：不是治疗动作，只是让左右机械臂进入稳定展示姿态
    # ============================================================

    right_treatment_ready_pose = [
        0.35,     # shoulder_pan_joint
        -0.85,    # shoulder_lift_joint
        1.15,     # elbow_joint
        -1.25,    # wrist_1_joint
        0.55,     # wrist_2_joint
        0.20,     # wrist_3_joint
    ]

    left_observe_ready_pose = [
        -0.35,    # shoulder_pan_joint
        -0.85,    # shoulder_lift_joint
        1.15,     # elbow_joint
        -1.25,    # wrist_1_joint
        -0.55,    # wrist_2_joint
        -0.20,    # wrist_3_joint
    ]

    print("[INFO] Applying right treatment-ready pose...")
    right_final = apply_pose(world, right_arm, right_treatment_ready_pose, steps=240)

    print("[INFO] Applying left observe-ready pose...")
    left_final = apply_pose(world, left_arm, left_observe_ready_pose, steps=240)

    for _ in range(80):
        world.step(render=True)

    result = {
        "scene_path": str(SCENE_PATH),
        "right_root": right_root,
        "left_root": left_root,
        "right_dof_names": list(right_arm.dof_names),
        "left_dof_names": list(left_arm.dof_names),
        "right_initial": to_list(right_initial),
        "left_initial": to_list(left_initial),
        "right_target_pose": right_treatment_ready_pose,
        "left_target_pose": left_observe_ready_pose,
        "right_final": to_list(right_final),
        "left_final": to_list(left_final),
        "right_movement_norm": float(np.linalg.norm(np.array(right_final) - np.array(right_initial))),
        "left_movement_norm": float(np.linalg.norm(np.array(left_final) - np.array(left_initial))),
        "status": "success_joint_preset_applied",
    }

    OUT_JSON.write_text(json.dumps(result, indent=2), encoding="utf-8")

    print("[INFO] Capturing image...")

    camera = rep.create.camera(
        position=(1.75, -2.35, 1.45),
        look_at=(0.0, 0.0, 0.9),
        focal_length=28,
    )

    render_product = rep.create.render_product(camera, (1280, 720))

    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(
        output_dir=str(OUT_DIR),
        rgb=True,
    )
    writer.attach([render_product])

    for _ in range(10):
        rep.orchestrator.step()
        simulation_app.update()
        time.sleep(0.03)

    writer.detach()

    print("=" * 90)
    print("[OK] Joint preset demo finished.")
    print("[OK] JSON:", OUT_JSON)
    print("[OK] IMG :", OUT_DIR)
    print("=" * 90)

    simulation_app.close()


if __name__ == "__main__":
    main()
