import json
import time
import shutil
from pathlib import Path

import numpy as np

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp


# ============================================================
# Isaac Sim Headless App
# ============================================================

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


# ============================================================
# Paths
# ============================================================

ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")

SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
CONFIG_PATH = ROOT / "configs" / "robot_config.json"
PRESET_PATH = ROOT / "configs" / "joint_presets_v1.json"
TASK_PLAN_PATH = ROOT / "outputs" / "task_plan.json"

OUT_DIR = ROOT / "outputs" / "numerical_ik_v1"
OUT_JSON = ROOT / "outputs" / "numerical_ik_v1.json"


# ============================================================
# Helper Functions
# ============================================================

def get_world_position(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()
    return np.array([float(t[0]), float(t[1]), float(t[2])], dtype=np.float32)


def distance(a, b):
    return float(np.linalg.norm(np.array(a, dtype=np.float32) - np.array(b, dtype=np.float32)))


def apply_pose(world, arm, pose, steps=80, render=True):
    pose = np.array(pose, dtype=np.float32)

    action = ArticulationAction(
        joint_positions=pose,
        joint_indices=np.arange(len(pose)),
    )

    for _ in range(steps):
        arm.apply_action(action)
        world.step(render=render)

    return np.array(arm.get_joint_positions(), dtype=np.float32)


def capture_image(out_dir, view_name="overview"):
    view_dir = out_dir / view_name
    view_dir.mkdir(parents=True, exist_ok=True)

    if view_name == "overview":
        camera = rep.create.camera(
            position=(1.70, -2.20, 1.35),
            look_at=(0.10, 0.0, 0.95),
            focal_length=32,
        )
    else:
        camera = rep.create.camera(
            position=(1.00, -1.15, 1.35),
            look_at=(0.18, 0.0, 1.03),
            focal_length=45,
        )

    render_product = rep.create.render_product(camera, (1280, 720))

    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(
        output_dir=str(view_dir),
        rgb=True,
    )
    writer.attach([render_product])

    for _ in range(10):
        rep.orchestrator.step()
        simulation_app.update()
        time.sleep(0.03)

    writer.detach()


def find_waypoint(task_plan, name):
    for wp in task_plan["arm_assignment"]["right_arm"]["waypoints"]:
        if wp["name"] == name:
            return np.array(wp["position"], dtype=np.float32)
    return None


# ============================================================
# Main
# ============================================================

def main():
    print("=" * 90)
    print("[NUMERICAL_IK_V1] Start")
    print("=" * 90)

    if not SCENE_PATH.exists():
        raise FileNotFoundError(f"Scene not found: {SCENE_PATH}")

    if not CONFIG_PATH.exists():
        raise FileNotFoundError(f"Robot config not found: {CONFIG_PATH}")

    if not PRESET_PATH.exists():
        raise FileNotFoundError(f"Joint preset not found: {PRESET_PATH}")

    if not TASK_PLAN_PATH.exists():
        raise FileNotFoundError(f"Task plan not found: {TASK_PLAN_PATH}")

    if OUT_DIR.exists():
        shutil.rmtree(OUT_DIR)
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    presets = json.loads(PRESET_PATH.read_text(encoding="utf-8"))
    task_plan = json.loads(TASK_PLAN_PATH.read_text(encoding="utf-8"))

    right_root = config["right_arm"]["root_path"]
    left_root = config["left_arm"]["root_path"]
    right_tool0 = config["right_arm"]["end_effector_path"]
    left_tool0 = config["left_arm"]["end_effector_path"]

    right_start_pose = np.array(
        presets["right_arm"]["treatment_ready_pose"],
        dtype=np.float32
    )

    left_observe_pose = np.array(
        presets["left_arm"]["observe_ready_pose"],
        dtype=np.float32
    )

    selected = task_plan["selected_target"]

    approach = find_waypoint(task_plan, "approach")
    treat = find_waypoint(task_plan, "treat")

    if approach is None:
        raise RuntimeError("Cannot find approach waypoint in task_plan.json")

    if treat is None:
        raise RuntimeError("Cannot find treat waypoint in task_plan.json")

    # V1 先优化 approach 点
    # 原因：真实治疗流程应该先到创面上方安全高度，再下降到 treat 点。
    target = approach

    print("[Scene]", SCENE_PATH)
    print("[Right root]", right_root)
    print("[Left root ]", left_root)
    print("[Right tool0]", right_tool0)
    print("[Left tool0 ]", left_tool0)
    print("[Selected target class]", selected["class"])
    print("[Approach target]", approach.tolist())
    print("[Treat target   ]", treat.tolist())
    print("[IK target      ]", target.tolist())
    print("[Right start pose]", right_start_pose.tolist())
    print("[Left observe pose]", left_observe_pose.tolist())

    # ========================================================
    # Open Stage
    # ========================================================

    ctx = omni.usd.get_context()
    ctx.open_stage(str(SCENE_PATH))

    for _ in range(180):
        simulation_app.update()

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Stage is None after opening scene.")

    # ========================================================
    # Build World and Articulations
    # ========================================================

    world = World(stage_units_in_meters=1.0)

    right_arm = Articulation(
        prim_path=right_root,
        name="right_ur5e_numerical_ik_v1",
    )

    left_arm = Articulation(
        prim_path=left_root,
        name="left_ur5e_numerical_ik_v1",
    )

    world.scene.add(right_arm)
    world.scene.add(left_arm)

    world.reset()

    for _ in range(100):
        world.step(render=True)

    try:
        right_arm.initialize()
    except Exception as e:
        print("[WARN] right_arm.initialize failed:", repr(e))

    try:
        left_arm.initialize()
    except Exception as e:
        print("[WARN] left_arm.initialize failed:", repr(e))

    for _ in range(50):
        world.step(render=True)

    print("[Right DOF names]", list(right_arm.dof_names))
    print("[Left DOF names ]", list(left_arm.dof_names))

    # ========================================================
    # Apply fixed left pose and right preset pose
    # ========================================================

    print("[INFO] Applying left observe pose...")
    apply_pose(world, left_arm, left_observe_pose, steps=180, render=True)

    print("[INFO] Applying right start pose...")
    apply_pose(world, right_arm, right_start_pose, steps=240, render=True)

    for _ in range(80):
        world.step(render=True)

    start_tool0 = get_world_position(stage, right_tool0)
    left_tool0_pos = get_world_position(stage, left_tool0)

    if start_tool0 is None:
        raise RuntimeError(f"Cannot get right tool0 world position: {right_tool0}")

    start_dist_approach = distance(start_tool0, approach)
    start_dist_treat = distance(start_tool0, treat)

    print("[START tool0]", start_tool0.tolist())
    print("[START distance to approach]", start_dist_approach)
    print("[START distance to treat   ]", start_dist_treat)

    best_pose = right_start_pose.copy()
    best_tool0 = start_tool0.copy()
    best_dist = start_dist_approach

    records = []

    # ========================================================
    # Numerical IK Search
    # ========================================================
    # 思路：
    # 不是求严格解析 IK，而是在当前最佳姿态附近做局部搜索。
    # 因为当前 tool0 已经距离 approach 约 8.4 cm，这种局部搜索足够稳定。
    # ========================================================

    step_sizes = [0.16, 0.12, 0.08, 0.05, 0.03, 0.018]

    # 每个关节相对起始预设的最大扰动范围，避免机械臂乱甩
    joint_limits_delta = np.array(
        [0.55, 0.45, 0.45, 0.50, 0.40, 0.40],
        dtype=np.float32
    )

    rng = np.random.default_rng(7)
    candidate_id = 0

    for round_id, step_size in enumerate(step_sizes):
        print()
        print("=" * 80)
        print(f"[ROUND {round_id}] step_size = {step_size}")
        print("=" * 80)

        local_iter = 0
        improved_in_round = True

        while improved_in_round and local_iter < 10:
            local_iter += 1
            improved_in_round = False

            candidates = []

            # 1. 单关节正负搜索
            for j in range(6):
                for sign in [-1.0, 1.0]:
                    pose = best_pose.copy()
                    pose[j] += sign * step_size

                    delta = pose - right_start_pose
                    delta = np.clip(delta, -joint_limits_delta, joint_limits_delta)
                    pose = right_start_pose + delta

                    candidates.append(pose)

            # 2. 双关节小范围组合搜索
            important_pairs = [
                (0, 1),
                (0, 2),
                (1, 2),
                (2, 3),
                (3, 4),
            ]

            for a, b in important_pairs:
                for sa in [-1.0, 1.0]:
                    for sb in [-1.0, 1.0]:
                        pose = best_pose.copy()
                        pose[a] += sa * step_size * 0.75
                        pose[b] += sb * step_size * 0.75

                        delta = pose - right_start_pose
                        delta = np.clip(delta, -joint_limits_delta, joint_limits_delta)
                        pose = right_start_pose + delta

                        candidates.append(pose)

            # 3. 随机扰动
            for _ in range(12):
                noise = rng.normal(0.0, step_size * 0.55, size=6).astype(np.float32)
                pose = best_pose + noise

                delta = pose - right_start_pose
                delta = np.clip(delta, -joint_limits_delta, joint_limits_delta)
                pose = right_start_pose + delta

                candidates.append(pose)

            for pose in candidates:
                final = apply_pose(world, right_arm, pose, steps=55, render=True)

                for _ in range(8):
                    world.step(render=True)

                tool0 = get_world_position(stage, right_tool0)

                if tool0 is None:
                    continue

                d_approach = distance(tool0, approach)
                d_treat = distance(tool0, treat)

                record = {
                    "candidate_id": int(candidate_id),
                    "round_id": int(round_id),
                    "local_iter": int(local_iter),
                    "step_size": float(step_size),
                    "pose": [float(x) for x in pose],
                    "final": [float(x) for x in final],
                    "tool0": [float(x) for x in tool0],
                    "distance_to_approach": float(d_approach),
                    "distance_to_treat": float(d_treat),
                }

                records.append(record)

                if d_approach + 1e-5 < best_dist:
                    best_dist = d_approach
                    best_pose = pose.copy()
                    best_tool0 = tool0.copy()
                    improved_in_round = True

                    print(
                        "[IMPROVED]",
                        "candidate=", candidate_id,
                        "dist_approach=", round(best_dist, 5),
                        "dist_treat=", round(d_treat, 5),
                        "pose=", [round(float(x), 3) for x in best_pose],
                        "tool0=", [round(float(x), 3) for x in best_tool0],
                    )

                candidate_id += 1

            # 每轮局部迭代后，回到当前最优位姿
            apply_pose(world, right_arm, best_pose, steps=100, render=True)

            if best_dist < 0.035:
                print("[STOP] approach distance below 3.5 cm.")
                break

        if best_dist < 0.035:
            break

    # ========================================================
    # Apply Best Pose and Capture
    # ========================================================

    print()
    print("=" * 90)
    print("[BEST RESULT]")
    print("best_pose:", best_pose.tolist())
    print("best_tool0:", best_tool0.tolist())
    print("best_distance_to_approach:", best_dist)
    print("best_distance_to_treat:", distance(best_tool0, treat))
    print("=" * 90)

    apply_pose(world, right_arm, best_pose, steps=260, render=True)

    for _ in range(100):
        world.step(render=True)

    final_tool0 = get_world_position(stage, right_tool0)
    final_dist_approach = distance(final_tool0, approach)
    final_dist_treat = distance(final_tool0, treat)

    capture_image(OUT_DIR, view_name="overview")
    capture_image(OUT_DIR, view_name="closeup")

    top_10 = sorted(records, key=lambda x: x["distance_to_approach"])[:10]

    result = {
        "status": "success_numerical_ik_v1",
        "scene_path": str(SCENE_PATH),
        "right_root": right_root,
        "left_root": left_root,
        "right_tool0_path": right_tool0,
        "left_tool0_path": left_tool0,
        "selected_target_class": selected["class"],
        "approach": [float(x) for x in approach],
        "treat": [float(x) for x in treat],
        "start_pose": [float(x) for x in right_start_pose],
        "start_tool0": [float(x) for x in start_tool0],
        "start_distance_to_approach": float(start_dist_approach),
        "start_distance_to_treat": float(start_dist_treat),
        "best_pose": [float(x) for x in best_pose],
        "best_tool0": [float(x) for x in best_tool0],
        "best_distance_to_approach": float(best_dist),
        "best_distance_to_treat": float(distance(best_tool0, treat)),
        "final_tool0": [float(x) for x in final_tool0],
        "final_distance_to_approach": float(final_dist_approach),
        "final_distance_to_treat": float(final_dist_treat),
        "left_tool0_pos": [float(x) for x in left_tool0_pos],
        "num_candidates": len(records),
        "top_10": top_10,
        "all_records": records,
    }

    OUT_JSON.write_text(
        json.dumps(result, indent=2, ensure_ascii=False),
        encoding="utf-8"
    )

    print("[OK] Saved JSON:", OUT_JSON)
    print("[OK] Saved images:", OUT_DIR)
    print("[OK] Numerical IK V1 finished.")

    simulation_app.close()


if __name__ == "__main__":
    main()
