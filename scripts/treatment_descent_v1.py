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
from pxr import Usd, UsdGeom, UsdLux, Sdf, Gf

from omni.isaac.core import World
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.utils.types import ArticulationAction


ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")

SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
CONFIG_PATH = ROOT / "configs" / "robot_config.json"
PRESET_PATH = ROOT / "configs" / "joint_presets_v1.json"
IK_PATH = ROOT / "outputs" / "numerical_ik_v1.json"
TASK_PLAN_PATH = ROOT / "outputs" / "task_plan.json"

OUT_DIR = ROOT / "outputs" / "treatment_descent_v1"
OUT_JSON = ROOT / "outputs" / "treatment_descent_v1.json"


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


def apply_pose(world, arm, pose, steps=80):
    pose = np.array(pose, dtype=np.float32)
    action = ArticulationAction(
        joint_positions=pose,
        joint_indices=np.arange(len(pose)),
    )
    for _ in range(steps):
        arm.apply_action(action)
        world.step(render=True)
    return np.array(arm.get_joint_positions(), dtype=np.float32)


def interpolate_pose(world, arm, start_pose, end_pose, n_steps=40, sim_steps_each=6):
    start_pose = np.array(start_pose, dtype=np.float32)
    end_pose = np.array(end_pose, dtype=np.float32)

    for i in range(n_steps + 1):
        alpha = i / n_steps
        pose = (1.0 - alpha) * start_pose + alpha * end_pose
        action = ArticulationAction(
            joint_positions=pose,
            joint_indices=np.arange(len(pose)),
        )
        for _ in range(sim_steps_each):
            arm.apply_action(action)
            world.step(render=True)


def add_lights(stage):
    for p in ["/World/TreatmentCaptureDomeLight", "/World/TreatmentCaptureSunLight"]:
        prim = stage.GetPrimAtPath(p)
        if prim and prim.IsValid():
            stage.RemovePrim(p)

    dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/TreatmentCaptureDomeLight"))
    dome.CreateIntensityAttr(160.0)
    dome.CreateColorAttr(Gf.Vec3f(0.96, 0.98, 1.0))

    sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/TreatmentCaptureSunLight"))
    sun.CreateIntensityAttr(260.0)
    sun.CreateAngleAttr(0.7)


def capture_view(name, position, look_at, focal_length):
    out_dir = OUT_DIR / name
    out_dir.mkdir(parents=True, exist_ok=True)

    camera = rep.create.camera(
        position=position,
        look_at=look_at,
        focal_length=focal_length,
    )

    render_product = rep.create.render_product(camera, (1280, 720))

    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(output_dir=str(out_dir), rgb=True)
    writer.attach([render_product])

    for _ in range(12):
        rep.orchestrator.step()
        simulation_app.update()
        time.sleep(0.03)

    writer.detach()
    print(f"[OK] captured {name}: {out_dir}")


def find_waypoint(task_plan, name):
    for wp in task_plan["arm_assignment"]["right_arm"]["waypoints"]:
        if wp["name"] == name:
            return np.array(wp["position"], dtype=np.float32)
    return None


def main():
    print("=" * 90)
    print("[TREATMENT_DESCENT_V1] Start")
    print("=" * 90)

    if OUT_DIR.exists():
        shutil.rmtree(OUT_DIR)
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    presets = json.loads(PRESET_PATH.read_text(encoding="utf-8"))
    ik = json.loads(IK_PATH.read_text(encoding="utf-8"))
    task_plan = json.loads(TASK_PLAN_PATH.read_text(encoding="utf-8"))

    right_root = config["right_arm"]["root_path"]
    left_root = config["left_arm"]["root_path"]
    right_tool0 = config["right_arm"]["end_effector_path"]
    left_tool0 = config["left_arm"]["end_effector_path"]

    approach = find_waypoint(task_plan, "approach")
    treat = find_waypoint(task_plan, "treat")
    retreat = find_waypoint(task_plan, "retreat")

    if approach is None or treat is None:
        raise RuntimeError("Cannot find approach/treat in task_plan.json")

    approach_pose = np.array(ik["best_pose"], dtype=np.float32)
    left_pose = np.array(presets["left_arm"]["observe_ready_pose"], dtype=np.float32)

    print("[Scene]", SCENE_PATH)
    print("[Right root]", right_root)
    print("[Right tool0]", right_tool0)
    print("[Approach target]", approach.tolist())
    print("[Treat target]", treat.tolist())
    print("[Retreat target]", retreat.tolist() if retreat is not None else None)
    print("[Approach pose]", approach_pose.tolist())

    ctx = omni.usd.get_context()
    ctx.open_stage(str(SCENE_PATH))

    for _ in range(180):
        simulation_app.update()

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Stage is None.")

    add_lights(stage)

    world = World(stage_units_in_meters=1.0)

    right_arm = Articulation(
        prim_path=right_root,
        name="right_arm_treatment_descent_v1",
    )

    left_arm = Articulation(
        prim_path=left_root,
        name="left_arm_treatment_descent_v1",
    )

    world.scene.add(right_arm)
    world.scene.add(left_arm)
    world.reset()

    for _ in range(120):
        world.step(render=True)

    try:
        right_arm.initialize()
        left_arm.initialize()
    except Exception as e:
        print("[WARN] articulation initialize failed:", repr(e))

    for _ in range(80):
        world.step(render=True)

    print("[INFO] Applying left observe pose")
    apply_pose(world, left_arm, left_pose, steps=180)

    print("[INFO] Applying right approach pose")
    apply_pose(world, right_arm, approach_pose, steps=260)

    for _ in range(80):
        world.step(render=True)

    approach_tool0 = get_world_position(stage, right_tool0)
    print("[Approach tool0]", approach_tool0.tolist())
    print("[Distance approach_tool0 to approach]", distance(approach_tool0, approach))
    print("[Distance approach_tool0 to treat]", distance(approach_tool0, treat))

    capture_view(
        name="stage_01_approach_overview",
        position=(1.70, -2.20, 1.35),
        look_at=(0.10, 0.0, 0.95),
        focal_length=32,
    )

    capture_view(
        name="stage_01_approach_tool",
        position=(0.95, -1.05, 1.42),
        look_at=(0.22, 0.0, 1.12),
        focal_length=55,
    )

    # ============================================================
    # Search treat pose near approach pose
    # ============================================================
    # 注意：
    # 这里不是大范围乱搜，而是在 approach_pose 附近搜索一个能更接近 treat 的姿态。
    # 这样更符合“从创面上方下降”的动作逻辑。
    # ============================================================

    best_pose = approach_pose.copy()
    best_tool0 = approach_tool0.copy()
    best_dist_treat = distance(best_tool0, treat)

    records = []

    rng = np.random.default_rng(17)

    # treat 搜索范围比 IK V1 更小，避免动作太夸张
    step_sizes = [0.08, 0.055, 0.035, 0.022, 0.014]

    joint_delta_limit = np.array(
        [0.18, 0.28, 0.28, 0.26, 0.18, 0.18],
        dtype=np.float32
    )

    candidate_id = 0

    for round_id, step_size in enumerate(step_sizes):
        print()
        print("=" * 80)
        print(f"[TREAT SEARCH ROUND {round_id}] step_size={step_size}")
        print("=" * 80)

        improved = True
        local_iter = 0

        while improved and local_iter < 8:
            local_iter += 1
            improved = False

            candidates = []

            # 单关节搜索
            for j in range(6):
                for s in [-1.0, 1.0]:
                    pose = best_pose.copy()
                    pose[j] += s * step_size

                    delta = pose - approach_pose
                    delta = np.clip(delta, -joint_delta_limit, joint_delta_limit)
                    pose = approach_pose + delta

                    candidates.append(pose)

            # 重点联合搜索：肩、肘、腕
            pairs = [
                (1, 2),
                (2, 3),
                (1, 3),
                (0, 1),
                (0, 2),
            ]

            for a, b in pairs:
                for sa in [-1.0, 1.0]:
                    for sb in [-1.0, 1.0]:
                        pose = best_pose.copy()
                        pose[a] += sa * step_size * 0.75
                        pose[b] += sb * step_size * 0.75

                        delta = pose - approach_pose
                        delta = np.clip(delta, -joint_delta_limit, joint_delta_limit)
                        pose = approach_pose + delta

                        candidates.append(pose)

            # 随机局部扰动
            for _ in range(16):
                noise = rng.normal(0.0, step_size * 0.55, size=6).astype(np.float32)
                pose = best_pose + noise

                delta = pose - approach_pose
                delta = np.clip(delta, -joint_delta_limit, joint_delta_limit)
                pose = approach_pose + delta

                candidates.append(pose)

            for pose in candidates:
                final = apply_pose(world, right_arm, pose, steps=55)

                for _ in range(8):
                    world.step(render=True)

                tool0 = get_world_position(stage, right_tool0)
                if tool0 is None:
                    continue

                d_app = distance(tool0, approach)
                d_treat = distance(tool0, treat)

                # 约束：treat 搜索不能离 approach 的水平位置太离谱
                # 允许靠近 treat，但不允许横向偏太多。
                xy_error = float(np.linalg.norm(tool0[:2] - treat[:2]))

                record = {
                    "candidate_id": int(candidate_id),
                    "round_id": int(round_id),
                    "local_iter": int(local_iter),
                    "step_size": float(step_size),
                    "pose": [float(x) for x in pose],
                    "final": [float(x) for x in final],
                    "tool0": [float(x) for x in tool0],
                    "distance_to_approach": float(d_app),
                    "distance_to_treat": float(d_treat),
                    "xy_error_to_treat": float(xy_error),
                }

                records.append(record)

                # 选择标准：
                # 1. treat 距离更小
                # 2. xy 误差不能太大
                # 3. tool0 不能低于 treat 太多，避免穿透
                if (
                    d_treat + 1e-5 < best_dist_treat
                    and xy_error < 0.08
                    and tool0[2] > treat[2] - 0.015
                ):
                    best_dist_treat = d_treat
                    best_pose = pose.copy()
                    best_tool0 = tool0.copy()
                    improved = True

                    print(
                        "[IMPROVED]",
                        "candidate=", candidate_id,
                        "d_treat=", round(best_dist_treat, 5),
                        "d_app=", round(d_app, 5),
                        "xy=", round(xy_error, 5),
                        "tool0=", [round(float(x), 3) for x in best_tool0],
                        "pose=", [round(float(x), 3) for x in best_pose],
                    )

                candidate_id += 1

            apply_pose(world, right_arm, best_pose, steps=100)

            if best_dist_treat < 0.04:
                print("[STOP] treat distance below 4 cm.")
                break

        if best_dist_treat < 0.04:
            break

    treat_pose = best_pose.copy()

    print()
    print("=" * 90)
    print("[BEST TREAT RESULT]")
    print("treat_pose:", treat_pose.tolist())
    print("treat_tool0:", best_tool0.tolist())
    print("distance_to_treat:", best_dist_treat)
    print("distance_to_approach:", distance(best_tool0, approach))
    print("=" * 90)

    # ============================================================
    # Generate three-stage motion:
    # approach -> treat -> retreat
    # ============================================================

    print("[INFO] Generating stage motion")

    apply_pose(world, right_arm, approach_pose, steps=180)

    capture_view(
        name="stage_02_before_descent",
        position=(0.95, -1.05, 1.42),
        look_at=(0.22, 0.0, 1.12),
        focal_length=55,
    )

    interpolate_pose(
        world,
        right_arm,
        approach_pose,
        treat_pose,
        n_steps=45,
        sim_steps_each=6,
    )

    for _ in range(80):
        world.step(render=True)

    final_treat_tool0 = get_world_position(stage, right_tool0)

    capture_view(
        name="stage_03_treat_overview",
        position=(1.70, -2.20, 1.35),
        look_at=(0.10, 0.0, 0.95),
        focal_length=32,
    )

    capture_view(
        name="stage_03_treat_tool",
        position=(0.95, -1.05, 1.42),
        look_at=(0.22, 0.0, 1.10),
        focal_length=55,
    )

    capture_view(
        name="stage_03_treat_top",
        position=(0.25, -0.35, 2.05),
        look_at=(0.22, 0.0, 1.05),
        focal_length=75,
    )

    # retreat：先简单回到 approach pose，后续 V2 再做更漂亮的撤离轨迹
    interpolate_pose(
        world,
        right_arm,
        treat_pose,
        approach_pose,
        n_steps=35,
        sim_steps_each=6,
    )

    for _ in range(80):
        world.step(render=True)

    retreat_tool0 = get_world_position(stage, right_tool0)

    capture_view(
        name="stage_04_retreat",
        position=(1.70, -2.20, 1.35),
        look_at=(0.10, 0.0, 0.95),
        focal_length=32,
    )

    top_10 = sorted(records, key=lambda x: x["distance_to_treat"])[:10]

    result = {
        "status": "success_treatment_descent_v1",
        "scene_path": str(SCENE_PATH),
        "right_root": right_root,
        "left_root": left_root,
        "right_tool0": right_tool0,
        "approach_target": [float(x) for x in approach],
        "treat_target": [float(x) for x in treat],
        "retreat_target": [float(x) for x in retreat] if retreat is not None else None,
        "approach_pose": [float(x) for x in approach_pose],
        "approach_tool0": [float(x) for x in approach_tool0],
        "approach_distance_to_approach": float(distance(approach_tool0, approach)),
        "approach_distance_to_treat": float(distance(approach_tool0, treat)),
        "treat_pose": [float(x) for x in treat_pose],
        "treat_tool0": [float(x) for x in best_tool0],
        "treat_distance_to_treat": float(best_dist_treat),
        "treat_distance_to_approach": float(distance(best_tool0, approach)),
        "final_treat_tool0": [float(x) for x in final_treat_tool0],
        "final_treat_distance_to_treat": float(distance(final_treat_tool0, treat)),
        "retreat_pose": [float(x) for x in approach_pose],
        "retreat_tool0": [float(x) for x in retreat_tool0],
        "num_candidates": len(records),
        "top_10": top_10,
        "all_records": records,
    }

    OUT_JSON.write_text(
        json.dumps(result, indent=2, ensure_ascii=False),
        encoding="utf-8"
    )

    print("[OK] Saved:", OUT_JSON)
    print("[OK] Saved images:", OUT_DIR)
    print("[DONE] Treatment Descent V1 finished.")

    simulation_app.close()


if __name__ == "__main__":
    main()
