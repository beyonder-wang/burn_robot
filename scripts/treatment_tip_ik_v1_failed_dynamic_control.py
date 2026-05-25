import os
import json
import math
import time
from pathlib import Path

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp


PROJECT_DIR = Path("/nvme-ssd/wangboyu/burn_robot_mvp")

SCENE_PATH = Path(os.environ.get(
    "IK_SCENE_PATH",
    str(PROJECT_DIR / "outputs/burn_robot_scene_with_ur5e_ee_v0.usda")
))

OUT_DIR = PROJECT_DIR / "outputs/treatment_tip_ik_v1"
OUT_DIR.mkdir(parents=True, exist_ok=True)

RESULT_JSON = OUT_DIR / "treatment_tip_ik_v1.json"
OUT_SCENE = PROJECT_DIR / "outputs/burn_robot_scene_treatment_tip_ik_v1.usda"

RIGHT_ROOT = "/World/UR5e_Right_Real"
TIP_PATH = "/World/UR5e_Right_Real/tool0/TreatmentTip"

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# 对应你当前右臂 USD 结构中的关节路径
JOINT_PATHS = [
    "/World/UR5e_Right_Real/base_link_inertia/shoulder_pan_joint",
    "/World/UR5e_Right_Real/shoulder_link/shoulder_lift_joint",
    "/World/UR5e_Right_Real/upper_arm_link/elbow_joint",
    "/World/UR5e_Right_Real/forearm_link/wrist_1_joint",
    "/World/UR5e_Right_Real/wrist_1_link/wrist_2_joint",
    "/World/UR5e_Right_Real/wrist_2_link/wrist_3_joint",
]

# 关节搜索范围，先给一个保守但够用的范围
JOINT_LIMITS = [
    (-2.80, 2.80),
    (-2.40, 0.20),
    (0.20, 2.20),
    (-2.80, 0.20),
    (-1.50, 1.50),
    (-1.50, 1.50),
]

DEFAULT_SEED = [1.25, -1.09, 1.39, -1.25, 0.55, 0.20]


def load_json(path):
    path = Path(path)
    if path.exists():
        return json.loads(path.read_text())
    return None


def save_json(path, data):
    Path(path).write_text(json.dumps(data, indent=2))


def vec3(x):
    return [float(x[0]), float(x[1]), float(x[2])]


def dist(a, b):
    return math.sqrt(sum((float(a[i]) - float(b[i])) ** 2 for i in range(3)))


def clamp_pose(q):
    out = []
    for value, lim in zip(q, JOINT_LIMITS):
        out.append(max(lim[0], min(lim[1], float(value))))
    return out


def load_target():
    """
    优先读取 outputs/world_targets.json。
    目标使用 severe 创面：
    - approach_position：创面上方安全高度
    - treatment_position：治疗高度
    """
    world_targets_path = PROJECT_DIR / "outputs/world_targets.json"
    data = load_json(world_targets_path)

    if data and "targets" in data and data["targets"]:
        targets = data["targets"]

        selected = None
        for t in targets:
            if t.get("class") == "severe":
                selected = t
                break

        if selected is None:
            selected = targets[0]

        center = selected.get("world_center", [0.22, 0.0, 0.989])
        approach = selected.get("approach_position", [center[0], center[1], center[2] + 0.18])
        treat = selected.get("treatment_position", [center[0], center[1], center[2] + 0.06])

        return {
            "source": str(world_targets_path),
            "class": selected.get("class", "unknown"),
            "world_center": vec3(center),
            "approach": vec3(approach),
            "treat": vec3(treat),
        }

    return {
        "source": "fallback_default",
        "class": "severe",
        "world_center": [0.22, 0.0, 0.989],
        "approach": [0.22, 0.0, 1.169],
        "treat": [0.22, 0.0, 1.049],
    }


def load_seed_pose():
    """
    优先使用前面 joint preset search 的 best pose。
    如果没有，就使用 DEFAULT_SEED。
    """
    candidate_files = [
        PROJECT_DIR / "outputs/joint_preset_search_v1.json",
        PROJECT_DIR / "outputs/numerical_ik_v1.json",
        PROJECT_DIR / "outputs/joint_preset_demo_v1.json",
    ]

    for p in candidate_files:
        data = load_json(p)
        if not data:
            continue

        if isinstance(data, dict):
            if "best" in data and isinstance(data["best"], dict):
                best = data["best"]
                if "right_pose" in best:
                    return clamp_pose(best["right_pose"]), str(p)
                if "pose" in best:
                    return clamp_pose(best["pose"]), str(p)

            if "best_pose" in data:
                return clamp_pose(data["best_pose"]), str(p)

            if "treat_pose" in data:
                return clamp_pose(data["treat_pose"]), str(p)

            if "right_final" in data:
                return clamp_pose(data["right_final"]), str(p)

    return clamp_pose(DEFAULT_SEED), "DEFAULT_SEED"


simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting",
    "width": 1280,
    "height": 720,
})

import omni.usd
import omni.timeline
from pxr import Usd, UsdGeom, UsdLux, Sdf, Gf

try:
    from omni.isaac.dynamic_control import _dynamic_control
except Exception:
    import omni.isaac.dynamic_control._dynamic_control as _dynamic_control


print("=" * 80)
print("[TreatmentTip IK V1] Start")
print("[Scene]", SCENE_PATH)
print("[Output]", OUT_DIR)
print("=" * 80, flush=True)

if not SCENE_PATH.exists():
    print("[ERROR] Scene not found:", SCENE_PATH)
    simulation_app.close()
    raise SystemExit(1)

ctx = omni.usd.get_context()
ctx.open_stage(str(SCENE_PATH))

for _ in range(180):
    simulation_app.update()

stage = ctx.get_stage()
if stage is None:
    print("[ERROR] Stage is None.")
    simulation_app.close()
    raise SystemExit(1)


# 检查关键 prim
required_prims = [RIGHT_ROOT, TIP_PATH]
for p in required_prims:
    prim = stage.GetPrimAtPath(p)
    print("[CHECK]", p, "valid=", prim.IsValid(), flush=True)
    if not prim.IsValid():
        print("[ERROR] Missing required prim:", p)
        simulation_app.close()
        raise SystemExit(1)


# 补光，避免截图太暗
for light_path in ["/World/IK_DomeLight", "/World/IK_DistantLight"]:
    prim = stage.GetPrimAtPath(light_path)
    if prim and prim.IsValid():
        stage.RemovePrim(light_path)

dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/IK_DomeLight"))
dome.CreateIntensityAttr(120.0)
dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))

sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/IK_DistantLight"))
sun.CreateIntensityAttr(250.0)
sun.CreateAngleAttr(0.8)


timeline = omni.timeline.get_timeline_interface()
timeline.play()

for _ in range(120):
    simulation_app.update()

dc = _dynamic_control.acquire_dynamic_control_interface()
INVALID = getattr(_dynamic_control, "INVALID_HANDLE", None)


def is_invalid_handle(h):
    if h is None:
        return True
    if INVALID is not None and h == INVALID:
        return True
    try:
        return int(h) == 0
    except Exception:
        return False


ARTICULATION_CANDIDATES = [
    "/World/UR5e_Right_Real/root_joint",
    "/World/UR5e_Right_Real",
]

articulation = None
articulation_path_used = None

for articulation_path in ARTICULATION_CANDIDATES:
    print(f"[IK] Trying articulation path: {articulation_path}")
    articulation = dc.get_articulation(articulation_path)

    if articulation:
        articulation_path_used = articulation_path
        print(f"[IK] Articulation found: {articulation_path_used}")
        break

if not articulation:
    print("[ERROR] Failed to find articulation from candidates:")
    for p in ARTICULATION_CANDIDATES:
        print(" -", p)
    simulation_app.close()
    raise SystemExit(1)
if is_invalid_handle(articulation):
    print("[ERROR] Cannot get articulation:", RIGHT_ROOT)
    simulation_app.close()
    raise SystemExit(1)

dof_handles = []
for name in JOINT_NAMES:
    h = dc.find_articulation_dof(articulation, name)
    print("[DOF]", name, "handle=", h, flush=True)
    if is_invalid_handle(h):
        print("[ERROR] Cannot find DOF:", name)
        simulation_app.close()
        raise SystemExit(1)
    dof_handles.append(h)


def get_world_pos(path):
    prim = stage.GetPrimAtPath(path)
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()
    return [float(t[0]), float(t[1]), float(t[2])]


def set_pose(q, settle_steps=45):
    q = clamp_pose(q)

    for h, v in zip(dof_handles, q):
        dc.set_dof_position_target(h, float(v))

    for _ in range(settle_steps):
        simulation_app.update()

    return get_world_pos(TIP_PATH)


def evaluate_pose(q, target, settle_steps=30):
    tip = set_pose(q, settle_steps=settle_steps)
    d = dist(tip, target)

    # 简单安全惩罚：治疗头低于 0.95m 时给惩罚，避免穿进床面
    safety_penalty = 0.0
    if tip[2] < 0.95:
        safety_penalty += (0.95 - tip[2]) * 5.0

    return d + safety_penalty, d, tip


def optimize_to_target(seed_pose, target, label):
    """
    坐标下降式数值 IK。
    不是最终高性能 IK，但足够完成 V1 验证。
    """
    q = clamp_pose(seed_pose)

    step_schedule = [0.28, 0.18, 0.10, 0.06, 0.035]
    best_score, best_dist, best_tip = evaluate_pose(q, target, settle_steps=60)

    history = []
    num_candidates = 0

    print()
    print(f"========== Optimize {label} ==========", flush=True)
    print("[Target]", target, flush=True)
    print("[Start pose]", q, flush=True)
    print("[Start tip]", best_tip, "distance=", best_dist, flush=True)

    for round_id, step in enumerate(step_schedule):
        improved_any = True
        local_iter = 0

        while improved_any and local_iter < 2:
            improved_any = False
            local_iter += 1

            for j in range(len(q)):
                current_best_for_joint = q[:]
                current_best_score = best_score
                current_best_dist = best_dist
                current_best_tip = best_tip

                for delta in [-step, step]:
                    cand = q[:]
                    cand[j] += delta
                    cand = clamp_pose(cand)

                    score, d_raw, tip = evaluate_pose(cand, target, settle_steps=25)
                    num_candidates += 1

                    record = {
                        "label": label,
                        "round": round_id,
                        "step": step,
                        "joint": JOINT_NAMES[j],
                        "delta": delta,
                        "pose": cand,
                        "tip": tip,
                        "distance": d_raw,
                        "score": score,
                    }
                    history.append(record)

                    if score < current_best_score:
                        current_best_score = score
                        current_best_dist = d_raw
                        current_best_tip = tip
                        current_best_for_joint = cand

                if current_best_score + 1e-6 < best_score:
                    q = current_best_for_joint
                    best_score = current_best_score
                    best_dist = current_best_dist
                    best_tip = current_best_tip
                    improved_any = True

            print(
                f"[{label}] round={round_id} step={step:.3f} "
                f"best_dist={best_dist:.5f} tip={best_tip} pose={q}",
                flush=True
            )

    set_pose(q, settle_steps=90)

    print(f"[{label}] Done.")
    print(f"[{label}] Final pose:", q)
    print(f"[{label}] Final tip :", best_tip)
    print(f"[{label}] Final distance:", best_dist, flush=True)

    return {
        "label": label,
        "pose": q,
        "tip": best_tip,
        "distance": best_dist,
        "score": best_score,
        "num_candidates": num_candidates,
        "history_tail": history[-20:],
    }


target_info = load_target()
seed_pose, seed_source = load_seed_pose()

print()
print("[Target info]")
print(json.dumps(target_info, indent=2), flush=True)
print("[Seed source]", seed_source)
print("[Seed pose]", seed_pose, flush=True)

start_tip = set_pose(seed_pose, settle_steps=100)

approach_result = optimize_to_target(
    seed_pose=seed_pose,
    target=target_info["approach"],
    label="approach"
)

treat_result = optimize_to_target(
    seed_pose=approach_result["pose"],
    target=target_info["treat"],
    label="treat"
)

# 最终停在 treatment pose
final_tip = set_pose(treat_result["pose"], settle_steps=120)

# 尝试把目标位置写到关节 drive target 中，方便保存后复现
# 注意：Isaac 的动态控制用弧度；USD drive target 通常以角度显示。
for joint_path, q_rad in zip(JOINT_PATHS, treat_result["pose"]):
    prim = stage.GetPrimAtPath(joint_path)
    if not prim.IsValid():
        continue

    q_deg = math.degrees(float(q_rad))

    for attr_name in [
        "drive:angular:physics:targetPosition",
        "state:angular:physics:position",
    ]:
        attr = prim.GetAttribute(attr_name)
        if attr:
            try:
                attr.Set(q_deg)
            except Exception:
                pass

# 保存最终场景
stage.GetRootLayer().Export(str(OUT_SCENE))

result = {
    "status": "success_treatment_tip_ik_v1",
    "scene_path": str(SCENE_PATH),
    "output_scene": str(OUT_SCENE),
    "right_root": RIGHT_ROOT,
    "tip_path": TIP_PATH,
    "joint_names": JOINT_NAMES,
    "joint_paths": JOINT_PATHS,
    "seed_source": seed_source,
    "seed_pose": seed_pose,
    "start_tip": start_tip,
    "target": target_info,
    "approach": approach_result,
    "treat": treat_result,
    "final_tip": final_tip,
    "final_distance_to_approach": dist(final_tip, target_info["approach"]),
    "final_distance_to_treat": dist(final_tip, target_info["treat"]),
    "pass_condition": {
        "treat_distance_less_than_5cm": dist(final_tip, target_info["treat"]) < 0.05,
        "treat_distance_less_than_8cm": dist(final_tip, target_info["treat"]) < 0.08,
        "treat_distance_less_than_12cm": dist(final_tip, target_info["treat"]) < 0.12,
    }
}

save_json(RESULT_JSON, result)

print()
print("=" * 80)
print("[TreatmentTip IK V1] Finished")
print("[Result JSON]", RESULT_JSON)
print("[Output scene]", OUT_SCENE)
print("[Final TreatmentTip]", final_tip)
print("[Distance to treat]", result["final_distance_to_treat"])
print("[Pass]", result["pass_condition"])
print("=" * 80, flush=True)

timeline.stop()

for _ in range(20):
    simulation_app.update()

simulation_app.close()
