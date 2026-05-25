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
OUT_DIR = ROOT / "outputs" / "robot_control_test_v1"
OUT_JSON = ROOT / "outputs" / "robot_control_test_v1.json"


def safe_list(x):
    if x is None:
        return None
    try:
        return [float(v) for v in x]
    except Exception:
        return str(x)


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    print("=" * 90)
    print("[CONTROL_TEST_V1]")
    print("[Scene] ", SCENE_PATH)
    print("[Config]", CONFIG_PATH)
    print("[Out]   ", OUT_DIR)
    print("=" * 90)

    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))

    right_root = config["right_arm"]["root_path"]
    left_root = config["left_arm"]["root_path"]

    print("[INFO] right_root:", right_root)
    print("[INFO] left_root :", left_root)

    ctx = omni.usd.get_context()
    ctx.open_stage(str(SCENE_PATH))

    for _ in range(180):
        simulation_app.update()

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Stage is None after opening scene.")

    right_prim = stage.GetPrimAtPath(right_root)
    left_prim = stage.GetPrimAtPath(left_root)

    print("[CHECK] right root valid:", right_prim.IsValid())
    print("[CHECK] left root valid :", left_prim.IsValid())

    if not right_prim.IsValid():
        raise RuntimeError(f"Right arm root not valid: {right_root}")

    world = World(stage_units_in_meters=1.0)

    right_arm = Articulation(
        prim_path=right_root,
        name="right_ur5e"
    )

    left_arm = Articulation(
        prim_path=left_root,
        name="left_ur5e"
    )

    world.scene.add(right_arm)
    world.scene.add(left_arm)

    print("[INFO] Resetting world...")
    world.reset()

    for _ in range(60):
        world.step(render=True)

    print("[INFO] Initializing articulations...")

    try:
        right_arm.initialize()
    except Exception as e:
        print("[WARN] right_arm.initialize() failed:", repr(e))

    try:
        left_arm.initialize()
    except Exception as e:
        print("[WARN] left_arm.initialize() failed:", repr(e))

    for _ in range(30):
        world.step(render=True)

    # ============================================================
    # 读取 DOF 信息
    # ============================================================

    result = {
        "scene_path": str(SCENE_PATH),
        "right_root": right_root,
        "left_root": left_root,
        "status": "started",
    }

    try:
        dof_names = list(right_arm.dof_names)
    except Exception:
        try:
            dof_names = list(right_arm.get_dof_names())
        except Exception as e:
            dof_names = []
            print("[WARN] Failed to read dof names:", repr(e))

    try:
        num_dof = int(right_arm.num_dof)
    except Exception:
        num_dof = len(dof_names)

    print("[INFO] right num_dof:", num_dof)
    print("[INFO] right dof_names:", dof_names)

    result["right_num_dof"] = num_dof
    result["right_dof_names"] = dof_names

    if num_dof <= 0:
        result["status"] = "failed_no_dof"
        OUT_JSON.write_text(json.dumps(result, indent=2), encoding="utf-8")
        raise RuntimeError("No DOF found on right arm articulation.")

    # ============================================================
    # 读取当前关节角
    # ============================================================

    try:
        current_positions = right_arm.get_joint_positions()
    except Exception as e:
        print("[WARN] get_joint_positions failed:", repr(e))
        current_positions = None

    if current_positions is None:
        current_positions = np.zeros(num_dof, dtype=np.float32)
    else:
        current_positions = np.array(current_positions, dtype=np.float32)

    print("[INFO] current_positions:", current_positions)

    # ============================================================
    # 构造一个非常小的安全动作
    # 目的：只验证 articulation 是否能被程序控制
    # 不要求到达创面
    # ============================================================

    target_positions = current_positions.copy()

    # 只动前 3 个主关节，小幅变化，避免剧烈碰撞
    if num_dof >= 1:
        target_positions[0] += 0.18
    if num_dof >= 2:
        target_positions[1] -= 0.12
    if num_dof >= 3:
        target_positions[2] += 0.12
    if num_dof >= 4:
        target_positions[3] -= 0.05
    if num_dof >= 5:
        target_positions[4] += 0.05
    if num_dof >= 6:
        target_positions[5] += 0.08

    print("[INFO] target_positions:", target_positions)

    result["current_positions"] = safe_list(current_positions)
    result["target_positions"] = safe_list(target_positions)

    # ============================================================
    # 应用动作
    # ============================================================

    joint_indices = np.arange(num_dof)

    action = ArticulationAction(
        joint_positions=target_positions,
        joint_indices=joint_indices
    )

    print("[INFO] Applying action...")

    for i in range(180):
        right_arm.apply_action(action)
        world.step(render=True)

    try:
        final_positions = right_arm.get_joint_positions()
    except Exception as e:
        print("[WARN] get final positions failed:", repr(e))
        final_positions = None

    print("[INFO] final_positions:", final_positions)

    result["final_positions"] = safe_list(final_positions)

    if final_positions is not None:
        final_positions_np = np.array(final_positions, dtype=np.float32)
        movement_norm = float(np.linalg.norm(final_positions_np - current_positions))
    else:
        movement_norm = None

    result["movement_norm"] = movement_norm
    print("[INFO] movement_norm:", movement_norm)

    if movement_norm is not None and movement_norm > 0.02:
        result["status"] = "success_robot_moved"
    else:
        result["status"] = "warning_motion_too_small_or_not_detected"

    # ============================================================
    # 渲染截图
    # ============================================================

    print("[INFO] Capturing final image...")

    camera = rep.create.camera(
        position=(1.7, -2.25, 1.45),
        look_at=(0.0, 0.0, 0.92),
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

    OUT_JSON.write_text(json.dumps(result, indent=2), encoding="utf-8")

    print("=" * 90)
    print("[OK] Control test finished.")
    print("[OK] Result json:", OUT_JSON)
    print("[OK] Images dir :", OUT_DIR)
    print("[OK] Status     :", result["status"])
    print("=" * 90)

    simulation_app.close()


if __name__ == "__main__":
    main()
