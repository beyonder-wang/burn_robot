# scripts/treatment_tip_ik_v2.py
from omni.isaac.kit import SimulationApp

simulation_app = SimulationApp(
    {
        "headless": True,
        "renderer": "RayTracedLighting",
        "width": 1280,
        "height": 720,
    }
)

import json
import math
import os
import time
from pathlib import Path

import numpy as np
import omni.usd
from pxr import UsdGeom

from omni.isaac.core import World
from omni.isaac.core.articulations import Articulation


# =========================
# Config
# =========================
PROJECT_ROOT = Path(__file__).resolve().parent.parent

SCENE_PATH = PROJECT_ROOT / "outputs" / "burn_robot_scene_with_ur5e_ee_v0.usda"
OUT_DIR = PROJECT_ROOT / "outputs" / "treatment_tip_ik_v2"
OUT_DIR.mkdir(parents=True, exist_ok=True)

OUT_JSON = OUT_DIR / "treatment_tip_ik_v2.json"
OUT_SCENE = PROJECT_ROOT / "outputs" / "burn_robot_scene_treatment_tip_ik_v2.usda"

RIGHT_ROOT = "/World/UR5e_Right_Real"
TIP_PATH = "/World/UR5e_Right_Real/tool0/TreatmentTip"

# 你的当前场景中 severe 创面的世界坐标
# 如果之后你更新了检测模块，这个点可以换成自动读取
TARGET_CLASS = "severe"
TARGET_TREAT = np.array([0.22, 0.0, 1.049], dtype=np.float64)

# 在治疗点上方留一个 approach 点
APPROACH_LIFT_Z = 0.08
TARGET_APPROACH = TARGET_TREAT + np.array([0.0, 0.0, APPROACH_LIFT_Z], dtype=np.float64)

# UR5e 6 个关节的简单安全范围（弧度）
JOINT_LIMITS = np.array(
    [
        [-2.0 * math.pi, 2.0 * math.pi],  # shoulder_pan_joint
        [-2.0 * math.pi, 2.0 * math.pi],  # shoulder_lift_joint
        [-2.0 * math.pi, 2.0 * math.pi],  # elbow_joint
        [-2.0 * math.pi, 2.0 * math.pi],  # wrist_1_joint
        [-2.0 * math.pi, 2.0 * math.pi],  # wrist_2_joint
        [-2.0 * math.pi, 2.0 * math.pi],  # wrist_3_joint
    ],
    dtype=np.float64,
)

# 粗到细的搜索步长
STEP_SCHEDULE = [0.20, 0.10, 0.05, 0.03, 0.015, 0.008, 0.004]

# 每个关节试探的比例
FACTOR_LIST = [-1.0, -0.5, 0.5, 1.0]


# =========================
# Helpers
# =========================
def log(msg: str):
    print(msg, flush=True)


def wait_updates(n=30):
    for _ in range(n):
        simulation_app.update()


def open_stage(stage_path: Path):
    ctx = omni.usd.get_context()
    ok = ctx.open_stage(str(stage_path))
    if not ok:
        raise RuntimeError(f"Failed to open stage: {stage_path}")
    wait_updates(60)


def save_stage_as(stage_path: Path):
    ctx = omni.usd.get_context()
    ok = ctx.save_as_stage(str(stage_path))
    if not ok:
        raise RuntimeError(f"Failed to save stage to: {stage_path}")


def get_world_translation(prim_path: str) -> np.ndarray:
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        raise RuntimeError(f"Invalid prim path: {prim_path}")

    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()
    return np.array([t[0], t[1], t[2]], dtype=np.float64)


def clip_q(q: np.ndarray) -> np.ndarray:
    q2 = q.copy()
    for i in range(len(q2)):
        q2[i] = np.clip(q2[i], JOINT_LIMITS[i, 0], JOINT_LIMITS[i, 1])
    return q2


def set_joint_positions(articulation: Articulation, q: np.ndarray, world: World):
    articulation.set_joint_positions(q.astype(np.float32))
    # 多 step 几次，让 FK / 变换稳定
    for _ in range(4):
        world.step(render=False)
        simulation_app.update()


def distance(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.linalg.norm(a - b))


def evaluate_pose(
    articulation: Articulation,
    world: World,
    q: np.ndarray,
    target_xyz: np.ndarray,
    q_seed: np.ndarray,
    reg_weight: float = 0.01,
):
    q = clip_q(q)
    set_joint_positions(articulation, q, world)

    tip_xyz = get_world_translation(TIP_PATH)
    d = distance(tip_xyz, target_xyz)

    # 轻微正则，避免姿态乱跳
    reg = float(np.linalg.norm(q - q_seed))
    score = d + reg_weight * reg
    return score, d, tip_xyz


def coordinate_descent(
    articulation: Articulation,
    world: World,
    q_init: np.ndarray,
    target_xyz: np.ndarray,
    tag: str,
    reg_weight: float = 0.01,
):
    q_best = q_init.copy()
    q_seed = q_init.copy()

    best_score, best_dist, best_tip = evaluate_pose(
        articulation, world, q_best, target_xyz, q_seed, reg_weight=reg_weight
    )
    candidate_count = 1

    log(f"\n========== [{tag}] start ==========")
    log(f"[{tag}] initial q = {np.round(q_best, 4).tolist()}")
    log(f"[{tag}] initial tip = {np.round(best_tip, 5).tolist()}")
    log(f"[{tag}] initial dist = {best_dist:.6f}")

    dof_names = articulation.dof_names

    for round_id, step in enumerate(STEP_SCHEDULE, start=1):
        improved_this_round = True
        log(f"\n[ROUND {round_id}] step={step:.6f}")

        while improved_this_round:
            improved_this_round = False

            for j, joint_name in enumerate(dof_names):
                local_best_score = best_score
                local_best_dist = best_dist
                local_best_q = q_best.copy()

                for factor in FACTOR_LIST:
                    q_try = q_best.copy()
                    q_try[j] += factor * step
                    q_try = clip_q(q_try)

                    score, d, tip_xyz = evaluate_pose(
                        articulation, world, q_try, target_xyz, q_seed, reg_weight=reg_weight
                    )
                    candidate_count += 1

                    log(
                        f"[CAND] joint={joint_name} factor={factor:+.2f} "
                        f"d={d:.6f} score={score:.6f}"
                    )

                    if score < local_best_score:
                        local_best_score = score
                        local_best_dist = d
                        local_best_q = q_try.copy()

                if local_best_score < best_score:
                    log(
                        f"[IMPROVE] {joint_name}: "
                        f"{best_dist:.6f} -> {local_best_dist:.6f}"
                    )
                    q_best = local_best_q
                    best_score = local_best_score
                    best_dist = local_best_dist
                    improved_this_round = True

    _, best_dist, best_tip = evaluate_pose(
        articulation, world, q_best, target_xyz, q_seed, reg_weight=reg_weight
    )

    log(f"\n========== [{tag}] done ==========")
    log(f"[{tag}] best q   = {np.round(q_best, 4).tolist()}")
    log(f"[{tag}] best tip = {np.round(best_tip, 5).tolist()}")
    log(f"[{tag}] best dist = {best_dist:.6f}")
    log(f"[{tag}] candidates = {candidate_count}")

    return {
        "best_pose": q_best.copy(),
        "best_tip": best_tip.copy(),
        "best_dist": float(best_dist),
        "num_candidates": int(candidate_count),
    }


# =========================
# Main
# =========================
def main():
    if not SCENE_PATH.exists():
        raise FileNotFoundError(f"Scene not found: {SCENE_PATH}")

    log("========== TreatmentTip IK V2 ==========")
    log(f"[Scene]  {SCENE_PATH}")
    log(f"[Output] {OUT_DIR}")

    open_stage(SCENE_PATH)

    world = World(stage_units_in_meters=1.0)
    wait_updates(20)

    articulation = Articulation(prim_path=RIGHT_ROOT, name="ur5e_right_real")
    world.scene.add(articulation)
    wait_updates(10)

    world.reset()
    wait_updates(20)
    articulation.initialize()
    wait_updates(20)

    if not articulation.handles_initialized:
        raise RuntimeError("Articulation failed to initialize.")

    if len(articulation.dof_names) != 6:
        log(f"[WARN] expected 6 DOFs, got {len(articulation.dof_names)}")
        log(f"[WARN] dof_names = {articulation.dof_names}")

    if TIP_PATH is None:
        raise RuntimeError("TIP_PATH is None")

    # 当前初始姿态
    q_start = np.array(articulation.get_joint_positions(), dtype=np.float64)
    set_joint_positions(articulation, q_start, world)
    start_tip = get_world_translation(TIP_PATH)

    start_d_approach = distance(start_tip, TARGET_APPROACH)
    start_d_treat = distance(start_tip, TARGET_TREAT)

    log(f"[START] q_start = {np.round(q_start, 4).tolist()}")
    log(f"[START] start_tip = {np.round(start_tip, 5).tolist()}")
    log(f"[START] d_to_approach = {start_d_approach:.6f}")
    log(f"[START] d_to_treat    = {start_d_treat:.6f}")

    # 1) 先求 approach pose
    approach_result = coordinate_descent(
        articulation=articulation,
        world=world,
        q_init=q_start,
        target_xyz=TARGET_APPROACH,
        tag="APPROACH",
        reg_weight=0.01,
    )
    q_approach = approach_result["best_pose"]

    # 2) 再从 approach pose 出发求 treat pose
    treat_result = coordinate_descent(
        articulation=articulation,
        world=world,
        q_init=q_approach,
        target_xyz=TARGET_TREAT,
        tag="TREAT",
        reg_weight=0.008,
    )
    q_treat = treat_result["best_pose"]

    # retreat 暂时就回到 approach
    q_retreat = q_approach.copy()

    # 最终把场景设到 treat pose 后保存
    set_joint_positions(articulation, q_treat, world)
    final_tip = get_world_translation(TIP_PATH)
    final_d_treat = distance(final_tip, TARGET_TREAT)

    save_stage_as(OUT_SCENE)

    result = {
        "status": "success_treatment_tip_ik_v2",
        "input_scene": str(SCENE_PATH),
        "output_scene": str(OUT_SCENE),
        "right_root": RIGHT_ROOT,
        "treatment_tip_path": TIP_PATH,
        "target": {
            "class": TARGET_CLASS,
            "approach": TARGET_APPROACH.tolist(),
            "treat": TARGET_TREAT.tolist(),
        },
        "start_pose": q_start.tolist(),
        "approach_pose": q_approach.tolist(),
        "treat_pose": q_treat.tolist(),
        "retreat_pose": q_retreat.tolist(),
        "start_treatment_tip": start_tip.tolist(),
        "approach_treatment_tip": approach_result["best_tip"].tolist(),
        "final_treatment_tip": final_tip.tolist(),
        "start_distance_to_approach": start_d_approach,
        "start_distance_to_treat": start_d_treat,
        "approach_distance_to_approach": approach_result["best_dist"],
        "approach_distance_to_treat": distance(approach_result["best_tip"], TARGET_TREAT),
        "final_distance_to_treat": final_d_treat,
        "approach_candidates": approach_result["num_candidates"],
        "treat_candidates": treat_result["num_candidates"],
        "dof_names": list(articulation.dof_names),
        "notes": [
            "V2 optimizes TreatmentTip directly.",
            "Approach target is lifted above treatment target by 8 cm.",
            "Retreat pose currently reuses approach pose.",
        ],
    }

    OUT_JSON.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")

    log("\n========== TreatmentTip IK V2 finished ==========")
    log(f"[JSON]  {OUT_JSON}")
    log(f"[USDA]  {OUT_SCENE}")
    log(f"[FINAL] d_treat = {final_d_treat:.6f}")

    simulation_app.close()


if __name__ == "__main__":
    main()