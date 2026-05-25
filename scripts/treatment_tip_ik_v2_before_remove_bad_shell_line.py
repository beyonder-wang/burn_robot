cd /nvme-ssd/wangboyu/burn_robot_mvp

cp scripts/treatment_tip_ik_v2.py scripts/treatment_tip_ik_v2_backup_before_fix.py

cat > scripts/treatment_tip_ik_v2.py <<'PY'
# scripts/treatment_tip_ik_v2.py
# TreatmentTip IK V2
# 不使用 dynamic_control.get_articulation()
# 不使用 omni.isaac.core.articulations.Articulation()
# 直接写 USD / PhysX revolute joint 的 angular drive targetPosition

try:
    from isaacsim import SimulationApp
except Exception:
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
from pathlib import Path

import numpy as np
import omni.usd
import omni.timeline

from pxr import UsdGeom, UsdPhysics, UsdLux, Sdf, Gf


# ============================================================
# Config
# ============================================================

PROJECT_ROOT = Path(__file__).resolve().parent.parent

INPUT_SCENE = PROJECT_ROOT / "outputs" / "burn_robot_scene_with_ur5e_ee_v0.usda"

OUT_DIR = PROJECT_ROOT / "outputs" / "treatment_tip_ik_v2"
OUT_DIR.mkdir(parents=True, exist_ok=True)

OUT_JSON = OUT_DIR / "treatment_tip_ik_v2.json"
OUT_LOG = OUT_DIR / "treatment_tip_ik_v2_log.txt"
OUT_SCENE = PROJECT_ROOT / "outputs" / "burn_robot_scene_treatment_tip_ik_v2.usda"

RIGHT_ROOT = "/World/UR5e_Right_Real"
TREATMENT_TIP_PATH = "/World/UR5e_Right_Real/tool0/TreatmentTip"

JOINTS = [
    (
        "shoulder_pan_joint",
        "/World/UR5e_Right_Real/base_link_inertia/shoulder_pan_joint",
    ),
    (
        "shoulder_lift_joint",
        "/World/UR5e_Right_Real/shoulder_link/shoulder_lift_joint",
    ),
    (
        "elbow_joint",
        "/World/UR5e_Right_Real/upper_arm_link/elbow_joint",
    ),
    (
        "wrist_1_joint",
        "/World/UR5e_Right_Real/forearm_link/wrist_1_joint",
    ),
    (
        "wrist_2_joint",
        "/World/UR5e_Right_Real/wrist_1_link/wrist_2_joint",
    ),
    (
        "wrist_3_joint",
        "/World/UR5e_Right_Real/wrist_2_link/wrist_3_joint",
    ),
]

DOF_NAMES = [x[0] for x in JOINTS]

# 当前 severe 创面治疗点
# 后续可以改成自动从 outputs/world_targets.json 读取
FALLBACK_TARGET_CLASS = "severe"
FALLBACK_TARGET_TREAT = np.array([0.22, 0.0, 1.049], dtype=np.float64)

APPROACH_LIFT_Z = 0.08

# 关节角限制，单位：rad
JOINT_LIMITS = np.array(
    [
        [-2.0 * math.pi, 2.0 * math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
    ],
    dtype=np.float64,
)

# 之前已经能接近创面的一组初始姿态
FALLBACK_SEED_Q = np.array(
    [1.25, -1.09, 1.39, -1.25, 0.55, 0.20],
    dtype=np.float64,
)

STEP_SCHEDULE = [0.16, 0.08, 0.04, 0.02, 0.01, 0.005]
FACTOR_LIST = [-1.0, -0.5, 0.5, 1.0]
MAX_PASSES_PER_STEP = 2

DRIVE_STIFFNESS = 85000.0
DRIVE_DAMPING = 9000.0
DRIVE_MAX_FORCE = 1200000.0

SETTLE_STEPS_FAST = 12
SETTLE_STEPS_FINAL = 80

SUCCESS_DIST_THRESHOLD = 0.10

LOG_LINES = []


# ============================================================
# Logging
# ============================================================

def log(msg):
    msg = str(msg)
    print(msg, flush=True)
    LOG_LINES.append(msg)


def save_log():
    OUT_LOG.write_text("\n".join(LOG_LINES), encoding="utf-8")


# ============================================================
# Stage helpers
# ============================================================

def wait_updates(n=30):
    for _ in range(n):
        simulation_app.update()


def get_stage():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Current USD stage is None.")
    return stage


def open_stage(path: Path):
    log(f"[OPEN] {path}")

    if not path.exists():
        raise FileNotFoundError(f"Scene file not found: {path}")

    ctx = omni.usd.get_context()
    ok = ctx.open_stage(str(path))
    if not ok:
        raise RuntimeError(f"Failed to open stage: {path}")

    wait_updates(100)

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Stage is None after open_stage.")

    return stage


def save_stage_as(path: Path):
    log(f"[SAVE] {path}")
    ok = omni.usd.get_context().save_as_stage(str(path))
    if not ok:
        raise RuntimeError(f"Failed to save stage as: {path}")


def prim_valid(path: str) -> bool:
    stage = get_stage()
    prim = stage.GetPrimAtPath(path)
    return bool(prim and prim.IsValid())


def require_prim(path: str):
    stage = get_stage()
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Invalid prim path: {path}")
    return prim


def get_world_translation(path: str) -> np.ndarray:
    prim = require_prim(path)
    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()
    return np.array([float(t[0]), float(t[1]), float(t[2])], dtype=np.float64)


def add_debug_sphere(path: str, position, radius=0.025, color=(1.0, 0.0, 0.0)):
    stage = get_stage()

    if stage.GetPrimAtPath(path).IsValid():
        stage.RemovePrim(path)

    sphere = UsdGeom.Sphere.Define(stage, Sdf.Path(path))
    sphere.CreateRadiusAttr(float(radius))

    xf = UsdGeom.Xformable(sphere.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(
        Gf.Vec3d(
            float(position[0]),
            float(position[1]),
            float(position[2]),
        )
    )

    gprim = UsdGeom.Gprim(sphere.GetPrim())
    gprim.CreateDisplayColorAttr(
        [
            Gf.Vec3f(
                float(color[0]),
                float(color[1]),
                float(color[2]),
            )
        ]
    )


def setup_light():
    stage = get_stage()

    if not stage.GetPrimAtPath("/World/IKV2_DomeLight").IsValid():
        dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/IKV2_DomeLight"))
        dome.CreateIntensityAttr(80.0)

    if not stage.GetPrimAtPath("/World/IKV2_DistantLight").IsValid():
        distant = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/IKV2_DistantLight"))
        distant.CreateIntensityAttr(120.0)
        distant.CreateAngleAttr(0.8)


# ============================================================
# Target / seed
# ============================================================

def safe_load_json(path: Path):
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def load_target():
    world_targets_path = PROJECT_ROOT / "outputs" / "world_targets.json"
    data = safe_load_json(world_targets_path)

    if isinstance(data, dict):
        targets = data.get("targets", [])
        if isinstance(targets, list) and len(targets) > 0:
            priority = {
                "severe": 0,
                "moderate": 1,
                "mild": 2,
            }

            targets = sorted(
                targets,
                key=lambda x: priority.get(str(x.get("class", "")).lower(), 99),
            )

            selected = targets[0]
            cls = str(selected.get("class", FALLBACK_TARGET_CLASS))

            for key in [
                "treat_position",
                "treatment_position",
                "treat",
                "world_center",
            ]:
                value = selected.get(key)
                if isinstance(value, list) and len(value) == 3:
                    arr = np.array(value, dtype=np.float64)

                    if key == "world_center":
                        arr = arr + np.array([0.0, 0.0, 0.06], dtype=np.float64)

                    log(f"[TARGET] loaded from {world_targets_path}")
                    log(f"[TARGET] class={cls}, key={key}, value={arr.tolist()}")
                    return cls, arr

    log("[TARGET] using fallback severe target")
    return FALLBACK_TARGET_CLASS, FALLBACK_TARGET_TREAT.copy()


def load_seed_pose():
    candidates = [
        PROJECT_ROOT / "outputs" / "treatment_tip_ik_v1" / "treatment_tip_ik_v1.json",
        PROJECT_ROOT / "outputs" / "numerical_ik_v1.json",
        PROJECT_ROOT / "outputs" / "robot_control_test_v1.json",
        PROJECT_ROOT / "outputs" / "joint_preset_demo_v1_success.json",
    ]

    possible_keys = [
        "treat_pose",
        "best_pose",
        "final_pose",
        "final_positions",
        "target_positions",
        "right_final",
    ]

    for path in candidates:
        data = safe_load_json(path)
        if not isinstance(data, dict):
            continue

        for key in possible_keys:
            value = data.get(key)
            if isinstance(value, list) and len(value) == 6:
                q = np.array(value, dtype=np.float64)
                log(f"[SEED] loaded from {path}, key={key}, q={np.round(q, 4).tolist()}")
                return q

    log(f"[SEED] using fallback q={np.round(FALLBACK_SEED_Q, 4).tolist()}")
    return FALLBACK_SEED_Q.copy()


# ============================================================
# Joint drive control
# ============================================================

def clip_q(q):
    q = np.array(q, dtype=np.float64).copy()
    for i in range(6):
        q[i] = float(np.clip(q[i], JOINT_LIMITS[i, 0], JOINT_LIMITS[i, 1]))
    return q


def ensure_angular_drive(joint_prim):
    try:
        drive = UsdPhysics.DriveAPI.Apply(joint_prim, "angular")
    except Exception:
        drive = UsdPhysics.DriveAPI(joint_prim, "angular")

    try:
        drive.CreateTypeAttr("force")
        drive.GetTypeAttr().Set("force")
    except Exception:
        pass

    try:
        drive.CreateStiffnessAttr(float(DRIVE_STIFFNESS))
        drive.GetStiffnessAttr().Set(float(DRIVE_STIFFNESS))
    except Exception:
        pass

    try:
        drive.CreateDampingAttr(float(DRIVE_DAMPING))
        drive.GetDampingAttr().Set(float(DRIVE_DAMPING))
    except Exception:
        pass

    try:
        drive.CreateMaxForceAttr(float(DRIVE_MAX_FORCE))
        drive.GetMaxForceAttr().Set(float(DRIVE_MAX_FORCE))
    except Exception:
        pass

    try:
        drive.CreateTargetVelocityAttr(0.0)
        drive.GetTargetVelocityAttr().Set(0.0)
    except Exception:
        pass

    return drive


def write_joint_target_rad(joint_path, value_rad):
    prim = require_prim(joint_path)
    drive = ensure_angular_drive(prim)

    # USD Physics angular targetPosition 通常使用 degree
    value_deg = math.degrees(float(value_rad))

    try:
        drive.CreateTargetPositionAttr(float(value_deg))
        drive.GetTargetPositionAttr().Set(float(value_deg))
    except Exception:
        attr = prim.CreateAttribute(
            "drive:angular:physics:targetPosition",
            Sdf.ValueTypeNames.Float,
            custom=False,
        )
        attr.Set(float(value_deg))


def apply_pose(q, settle_steps=SETTLE_STEPS_FAST):
    q = clip_q(q)

    for i, (_, joint_path) in enumerate(JOINTS):
        write_joint_target_rad(joint_path, q[i])

    for _ in range(settle_steps):
        simulation_app.update()

    return q


def validate_paths():
    log("\n========== Validate paths ==========")

    paths = [RIGHT_ROOT, TREATMENT_TIP_PATH]
    paths.extend([p for _, p in JOINTS])

    ok_all = True
    for p in paths:
        ok = prim_valid(p)
        log(f"[CHECK] {p} valid={ok}")
        ok_all = ok_all and ok

    if not ok_all:
        raise RuntimeError("Some required prim paths are invalid.")

    log("========== Path validation passed ==========")


# ============================================================
# IK search
# ============================================================

def distance(a, b):
    return float(np.linalg.norm(np.asarray(a, dtype=np.float64) - np.asarray(b, dtype=np.float64)))


def evaluate_pose(q, target_xyz, q_seed, reg_weight):
    q = apply_pose(q, settle_steps=SETTLE_STEPS_FAST)
    tip = get_world_translation(TREATMENT_TIP_PATH)

    d = distance(tip, target_xyz)
    reg = float(np.linalg.norm(q - q_seed))
    score = d + reg_weight * reg

    return score, d, tip


def coordinate_descent(q_init, target_xyz, tag, reg_weight):
    q_seed = clip_q(q_init)
    q_best = q_seed.copy()

    best_score, best_dist, best_tip = evaluate_pose(
        q_best,
        target_xyz,
        q_seed,
        reg_weight,
    )

    candidate_count = 1

    log(f"\n========== {tag} search ==========")
    log(f"[{tag}] target = {np.round(target_xyz, 5).tolist()}")
    log(f"[{tag}] start q = {np.round(q_best, 5).tolist()}")
    log(f"[{tag}] start tip = {np.round(best_tip, 5).tolist()}")
    log(f"[{tag}] start dist = {best_dist:.6f}")

    for round_id, step in enumerate(STEP_SCHEDULE, start=1):
        log(f"\n[{tag}] ROUND {round_id}, step={step}")

        for pass_id in range(1, MAX_PASSES_PER_STEP + 1):
            improved = False
            log(f"[{tag}] pass {pass_id}/{MAX_PASSES_PER_STEP}")

            for j, joint_name in enumerate(DOF_NAMES):
                local_best_score = best_score
                local_best_dist = best_dist
                local_best_tip = best_tip.copy()
                local_best_q = q_best.copy()

                for factor in FACTOR_LIST:
                    q_try = q_best.copy()
                    q_try[j] += factor * step
                    q_try = clip_q(q_try)

                    score, d, tip = evaluate_pose(
                        q_try,
                        target_xyz,
                        q_seed,
                        reg_weight,
                    )
                    candidate_count += 1

                    log(
                        f"[CAND] {tag} "
                        f"joint={joint_name:<20s} "
                        f"factor={factor:+.2f} "
                        f"d={d:.5f} "
                        f"score={score:.5f}"
                    )

                    if score < local_best_score:
                        local_best_score = score
                        local_best_dist = d
                        local_best_tip = tip.copy()
                        local_best_q = q_try.copy()

                if local_best_score + 1e-9 < best_score:
                    log(
                        f"[IMPROVE] {tag} {joint_name}: "
                        f"{best_dist:.6f} -> {local_best_dist:.6f}"
                    )
                    best_score = local_best_score
                    best_dist = local_best_dist
                    best_tip = local_best_tip.copy()
                    q_best = local_best_q.copy()
                    improved = True

            if not improved:
                log(f"[{tag}] no more improvement in this pass")
                break

    q_best = apply_pose(q_best, settle_steps=SETTLE_STEPS_FINAL)
    final_tip = get_world_translation(TREATMENT_TIP_PATH)
    final_dist = distance(final_tip, target_xyz)

    log(f"\n========== {tag} result ==========")
    log(f"[{tag}] best q = {np.round(q_best, 6).tolist()}")
    log(f"[{tag}] best tip = {np.round(final_tip, 6).tolist()}")
    log(f"[{tag}] best dist = {final_dist:.6f}")
    log(f"[{tag}] candidates = {candidate_count}")

    return {
        "pose": q_best.copy(),
        "tip": final_tip.copy(),
        "distance": float(final_dist),
        "score": float(best_score),
        "num_candidates": int(candidate_count),
    }


# ============================================================
# Main
# ============================================================

def main():
    log("========== TreatmentTip IK V2 ==========")
    log(f"[PROJECT_ROOT] {PROJECT_ROOT}")
    log(f"[INPUT_SCENE]  {INPUT_SCENE}")
    log(f"[OUT_DIR]      {OUT_DIR}")
    log(f"[OUT_JSON]     {OUT_JSON}")
    log(f"[OUT_SCENE]    {OUT_SCENE}")

    open_stage(INPUT_SCENE)
    setup_light()
    validate_paths()

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    wait_updates(120)

    target_class, target_treat = load_target()
    target_approach = target_treat + np.array([0.0, 0.0, APPROACH_LIFT_Z], dtype=np.float64)

    add_debug_sphere(
        "/World/IKV2_TargetTreat",
        target_treat,
        radius=0.025,
        color=(1.0, 0.0, 0.0),
    )

    add_debug_sphere(
        "/World/IKV2_TargetApproach",
        target_approach,
        radius=0.018,
        color=(0.0, 1.0, 0.0),
    )

    q_seed = load_seed_pose()
    q_seed = clip_q(q_seed)

    apply_pose(q_seed, settle_steps=SETTLE_STEPS_FINAL)

    start_tip = get_world_translation(TREATMENT_TIP_PATH)
    start_d_approach = distance(start_tip, target_approach)
    start_d_treat = distance(start_tip, target_treat)

    log("\n========== Start ==========")
    log(f"[TARGET_CLASS] {target_class}")
    log(f"[TARGET_TREAT] {np.round(target_treat, 6).tolist()}")
    log(f"[TARGET_APPROACH] {np.round(target_approach, 6).tolist()}")
    log(f"[START_Q] {np.round(q_seed, 6).tolist()}")
    log(f"[START_TIP] {np.round(start_tip, 6).tolist()}")
    log(f"[START_D_APPROACH] {start_d_approach:.6f}")
    log(f"[START_D_TREAT] {start_d_treat:.6f}")

    approach_result = coordinate_descent(
        q_init=q_seed,
        target_xyz=target_approach,
        tag="APPROACH",
        reg_weight=0.010,
    )

    q_approach = approach_result["pose"]

    treat_result = coordinate_descent(
        q_init=q_approach,
        target_xyz=target_treat,
        tag="TREAT",
        reg_weight=0.006,
    )

    q_treat = treat_result["pose"]
    q_retreat = q_approach.copy()

    apply_pose(q_treat, settle_steps=SETTLE_STEPS_FINAL)

    final_tip = get_world_translation(TREATMENT_TIP_PATH)
    final_d_treat = distance(final_tip, target_treat)
    final_d_approach = distance(final_tip, target_approach)

    save_stage_as(OUT_SCENE)

    status = (
        "success_treatment_tip_ik_v2"
        if final_d_treat <= SUCCESS_DIST_THRESHOLD
        else "partial_success_treatment_tip_ik_v2"
    )

    result = {
        "status": status,
        "input_scene": str(INPUT_SCENE),
        "output_scene": str(OUT_SCENE),
        "right_root": RIGHT_ROOT,
        "treatment_tip_path": TREATMENT_TIP_PATH,
        "control_method": "direct_usd_physx_drive_target_position",
        "target": {
            "class": target_class,
            "treat": target_treat.tolist(),
            "approach": target_approach.tolist(),
            "approach_lift_z": APPROACH_LIFT_Z,
        },
        "dof_names": DOF_NAMES,
        "joint_paths": {name: path for name, path in JOINTS},
        "start_pose": q_seed.tolist(),
        "approach_pose": q_approach.tolist(),
        "treat_pose": q_treat.tolist(),
        "retreat_pose": q_retreat.tolist(),
        "start_treatment_tip": start_tip.tolist(),
        "approach_treatment_tip": approach_result["tip"].tolist(),
        "final_treatment_tip": final_tip.tolist(),
        "start_distance_to_approach": float(start_d_approach),
        "start_distance_to_treat": float(start_d_treat),
        "approach_distance_to_approach": float(approach_result["distance"]),
        "approach_distance_to_treat": float(distance(approach_result["tip"], target_treat)),
        "final_distance_to_approach": float(final_d_approach),
        "final_distance_to_treat": float(final_d_treat),
        "approach_candidates": int(approach_result["num_candidates"]),
        "treat_candidates": int(treat_result["num_candidates"]),
        "num_candidates": int(approach_result["num_candidates"] + treat_result["num_candidates"]),
        "notes": [
            "V2 controls USD PhysX angular drive targetPosition directly.",
            "Internal joint unit is radian.",
            "USD angular drive targetPosition is written in degree.",
            "Retreat pose currently reuses approach pose.",
            "Next step can use this JSON to generate trajectory animation.",
        ],
    }

    OUT_JSON.write_text(
        json.dumps(result, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )

    save_log()

    log("\n========== Finished ==========")
    log(f"[STATUS] {status}")
    log(f"[JSON] {OUT_JSON}")
    log(f"[LOG] {OUT_LOG}")
    log(f"[USDA] {OUT_SCENE}")
    log(f"[FINAL_D_TREAT] {final_d_treat:.6f}")

    timeline.stop()
    wait_updates(10)
    simulation_app.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        log("\n========== Failed ==========")
        log(repr(e))
        save_log()
        try:
            simulation_app.close()
        except Exception:
            pass
        raise
PY