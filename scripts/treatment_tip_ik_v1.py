import os
import json
import math
from pathlib import Path

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp


PROJECT_ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")

SCENE_PATH = Path(os.environ.get(
    "IK_SCENE_PATH",
    str(PROJECT_ROOT / "outputs/burn_robot_scene_with_ur5e_ee_v0.usda")
))

TARGET_JSON = Path(os.environ.get(
    "IK_TARGET_JSON",
    str(PROJECT_ROOT / "outputs/world_targets.json")
))

OUT_DIR = Path(os.environ.get(
    "IK_OUT_DIR",
    str(PROJECT_ROOT / "outputs/treatment_tip_ik_v1")
))

OUT_SCENE = Path(os.environ.get(
    "IK_OUT_SCENE",
    str(PROJECT_ROOT / "outputs/burn_robot_scene_treatment_tip_ik_v1.usda")
))

OUT_JSON = OUT_DIR / "treatment_tip_ik_v1.json"
OUT_DIR.mkdir(parents=True, exist_ok=True)


simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting",
    "width": 1280,
    "height": 720,
})


import omni.usd
import omni.timeline
from pxr import UsdGeom, UsdPhysics, UsdLux, Sdf, Gf


RIGHT_ROOT = "/World/UR5e_Right_Real"
RIGHT_TOOL0 = "/World/UR5e_Right_Real/tool0"
TREATMENT_TIP = "/World/UR5e_Right_Real/tool0/TreatmentTip"

RIGHT_JOINT_PATHS = [
    "/World/UR5e_Right_Real/base_link_inertia/shoulder_pan_joint",
    "/World/UR5e_Right_Real/shoulder_link/shoulder_lift_joint",
    "/World/UR5e_Right_Real/upper_arm_link/elbow_joint",
    "/World/UR5e_Right_Real/forearm_link/wrist_1_joint",
    "/World/UR5e_Right_Real/wrist_1_link/wrist_2_joint",
    "/World/UR5e_Right_Real/wrist_2_link/wrist_3_joint",
]

RIGHT_DOF_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

DEFAULT_START_POSE = [
    1.25,
    -1.09,
    1.39,
    -1.25,
    0.55,
    0.20,
]

JOINT_LIMITS = [
    (-3.0, 3.0),
    (-2.6, 0.8),
    (-0.8, 2.6),
    (-3.0, 1.2),
    (-1.8, 1.8),
    (-1.8, 1.8),
]

STEP_SCHEDULE = [0.35, 0.22, 0.13, 0.07, 0.035]
DELTA_FACTORS = [-1.0, -0.5, 0.0, 0.5, 1.0]
SETTLE_STEPS = int(os.environ.get("IK_SETTLE_STEPS", "60"))


def read_json(path):
    return json.loads(Path(path).read_text())


def write_json(path, data):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(data, indent=2, ensure_ascii=False))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def clamp_pose(pose):
    out = []
    for i, q in enumerate(pose):
        lo, hi = JOINT_LIMITS[i]
        out.append(clamp(float(q), lo, hi))
    return out


def dist(a, b):
    return math.sqrt(
        (float(a[0]) - float(b[0])) ** 2
        + (float(a[1]) - float(b[1])) ** 2
        + (float(a[2]) - float(b[2])) ** 2
    )


def get_world_position(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None
    cache = UsdGeom.XformCache()
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()
    return [float(t[0]), float(t[1]), float(t[2])]


def set_joint_pose(stage, pose_rad):
    pose_rad = clamp_pose(pose_rad)

    for joint_path, q_rad in zip(RIGHT_JOINT_PATHS, pose_rad):
        prim = stage.GetPrimAtPath(joint_path)
        if not prim or not prim.IsValid():
            raise RuntimeError(f"Joint not found: {joint_path}")

        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        if not drive:
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")

        q_deg = math.degrees(float(q_rad))

        drive.CreateTargetPositionAttr().Set(q_deg)
        drive.CreateStiffnessAttr().Set(800000.0)
        drive.CreateDampingAttr().Set(80000.0)
        drive.CreateMaxForceAttr().Set(100000000.0)


def settle(n=SETTLE_STEPS):
    for _ in range(int(n)):
        simulation_app.update()


def load_target():
    data = read_json(TARGET_JSON)
    targets = data.get("targets", [])
    if not targets:
        raise RuntimeError("No targets found in outputs/world_targets.json")

    selected = None
    for cls in ["severe", "moderate", "mild"]:
        for t in targets:
            if str(t.get("class", "")).lower() == cls:
                selected = t
                break
        if selected:
            break

    if selected is None:
        selected = targets[0]

    center = selected["world_center"]
    approach = selected.get("approach_position", [center[0], center[1], center[2] + 0.18])
    treat = selected.get("treat_position", [center[0], center[1], center[2] + 0.06])

    return {
        "class": selected.get("class", "unknown"),
        "world_center": [float(x) for x in center],
        "approach": [float(x) for x in approach],
        "treat": [float(x) for x in treat],
        "raw": selected,
    }


def find_pose_recursive(obj):
    keys = [
        "best_pose",
        "right_pose",
        "right_final",
        "final_pose",
        "target_positions",
        "final_positions",
        "treat_pose",
    ]

    if isinstance(obj, dict):
        for k in keys:
            if k in obj:
                v = obj[k]
                if isinstance(v, list) and len(v) == 6 and all(isinstance(x, (int, float)) for x in v):
                    return [float(x) for x in v]

        if "best" in obj:
            found = find_pose_recursive(obj["best"])
            if found is not None:
                return found

        for v in obj.values():
            found = find_pose_recursive(v)
            if found is not None:
                return found

    if isinstance(obj, list):
        if len(obj) == 6 and all(isinstance(x, (int, float)) for x in obj):
            return [float(x) for x in obj]

        for v in obj:
            found = find_pose_recursive(v)
            if found is not None:
                return found

    return None


def load_start_pose():
    candidate_files = [
        PROJECT_ROOT / "outputs/joint_preset_search_v1.json",
        PROJECT_ROOT / "outputs/numerical_ik_v1.json",
        PROJECT_ROOT / "outputs/joint_preset_demo_v1_success.json",
        PROJECT_ROOT / "outputs/joint_preset_demo_v1.json",
    ]

    for fp in candidate_files:
        if fp.exists():
            try:
                data = read_json(fp)
                pose = find_pose_recursive(data)
                if pose is not None:
                    print(f"[START POSE] Loaded from {fp}: {pose}")
                    return clamp_pose(pose)
            except Exception as e:
                print(f"[START POSE] Skip {fp}: {e}")

    print("[START POSE] Use default:", DEFAULT_START_POSE)
    return clamp_pose(DEFAULT_START_POSE)


def add_marker(stage, path, pos, radius=0.015):
    if stage.GetPrimAtPath(path).IsValid():
        stage.RemovePrim(path)

    sphere = UsdGeom.Sphere.Define(stage, Sdf.Path(path))
    sphere.CreateRadiusAttr(float(radius))

    xform = UsdGeom.Xformable(sphere.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(pos[0]), float(pos[1]), float(pos[2])))


def evaluate_pose(stage, pose, target, candidate_id, round_id):
    set_joint_pose(stage, pose)
    settle()

    tip = get_world_position(stage, TREATMENT_TIP)
    tool0 = get_world_position(stage, RIGHT_TOOL0)

    if tip is None:
        raise RuntimeError(f"Cannot get TreatmentTip world position: {TREATMENT_TIP}")

    d_app = dist(tip, target["approach"])
    d_treat = dist(tip, target["treat"])

    score = d_treat + 0.10 * d_app

    return {
        "candidate_id": int(candidate_id),
        "round_id": int(round_id),
        "pose": [float(x) for x in pose],
        "tool0": tool0,
        "treatment_tip": tip,
        "distance_to_approach": float(d_app),
        "distance_to_treat": float(d_treat),
        "score": float(score),
    }


print("=" * 90)
print("[TreatmentTip IK V1] Start")
print("[Scene]", SCENE_PATH)
print("[Target JSON]", TARGET_JSON)
print("[Output]", OUT_DIR)
print("=" * 90)

if not SCENE_PATH.exists():
    raise FileNotFoundError(f"Scene not found: {SCENE_PATH}")

if not TARGET_JSON.exists():
    raise FileNotFoundError(f"Target json not found: {TARGET_JSON}")

ctx = omni.usd.get_context()
ctx.open_stage(str(SCENE_PATH))

for _ in range(220):
    simulation_app.update()

stage = ctx.get_stage()
if stage is None:
    raise RuntimeError("Stage is None")

for p in [RIGHT_ROOT, RIGHT_TOOL0, TREATMENT_TIP] + RIGHT_JOINT_PATHS:
    valid = stage.GetPrimAtPath(p).IsValid()
    print(f"[CHECK] {p} valid={valid}")
    if not valid:
        raise RuntimeError(f"Missing prim: {p}")

target = load_target()
start_pose = load_start_pose()

print("[TARGET]", target)
print("[START POSE]", start_pose)

for light_path in ["/World/IKV1_DomeLight", "/World/IKV1_KeyLight"]:
    if stage.GetPrimAtPath(light_path).IsValid():
        stage.RemovePrim(light_path)

dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/IKV1_DomeLight"))
dome.CreateIntensityAttr(120.0)
dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))

key = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/IKV1_KeyLight"))
key.CreateIntensityAttr(220.0)
key.CreateAngleAttr(0.7)

timeline = omni.timeline.get_timeline_interface()
timeline.play()
settle(100)

evaluations = []
candidate_id = 0

start_eval = evaluate_pose(stage, start_pose, target, candidate_id, -1)
evaluations.append(start_eval)
candidate_id += 1

best_eval = start_eval
best_pose = list(start_pose)

print("[START] tip:", start_eval["treatment_tip"])
print("[START] d_app:", start_eval["distance_to_approach"])
print("[START] d_treat:", start_eval["distance_to_treat"])
print("[START] score:", start_eval["score"])

for round_id, step in enumerate(STEP_SCHEDULE):
    print("=" * 90)
    print(f"[ROUND {round_id}] step={step}")
    print("=" * 90)

    for joint_idx, joint_name in enumerate(RIGHT_DOF_NAMES):
        local_best_eval = best_eval
        local_best_pose = list(best_pose)

        for factor in DELTA_FACTORS:
            candidate_pose = list(best_pose)
            candidate_pose[joint_idx] += step * factor
            candidate_pose = clamp_pose(candidate_pose)

            ev = evaluate_pose(stage, candidate_pose, target, candidate_id, round_id)
            evaluations.append(ev)
            candidate_id += 1

            print(
                f"[CAND] joint={joint_name} factor={factor:+.2f} "
                f"d_app={ev['distance_to_approach']:.5f} "
                f"d_treat={ev['distance_to_treat']:.5f} "
                f"score={ev['score']:.5f}"
            )

            if ev["score"] < local_best_eval["score"]:
                local_best_eval = ev
                local_best_pose = candidate_pose

        if local_best_eval["score"] < best_eval["score"]:
            print(
                f"[IMPROVE] {joint_name}: "
                f"{best_eval['score']:.5f} -> {local_best_eval['score']:.5f}"
            )
            best_eval = local_best_eval
            best_pose = list(local_best_pose)
        else:
            print(f"[KEEP] {joint_name}")

print("=" * 90)
print("[FINAL] Applying best pose")
print("=" * 90)

set_joint_pose(stage, best_pose)
settle(160)

final_tool0 = get_world_position(stage, RIGHT_TOOL0)
final_tip = get_world_position(stage, TREATMENT_TIP)

final_d_app = dist(final_tip, target["approach"])
final_d_treat = dist(final_tip, target["treat"])
final_score = final_d_treat + 0.10 * final_d_app

add_marker(stage, "/World/Debug_Target_Approach", target["approach"], 0.018)
add_marker(stage, "/World/Debug_Target_Treat", target["treat"], 0.018)
add_marker(stage, "/World/Debug_Final_TreatmentTip", final_tip, 0.014)

timeline.stop()

OUT_SCENE.parent.mkdir(parents=True, exist_ok=True)
stage.GetRootLayer().Export(str(OUT_SCENE))

top_10 = sorted(evaluations, key=lambda x: x["score"])[:10]

result = {
    "status": "success_treatment_tip_ik_v1",
    "scene_path": str(SCENE_PATH),
    "target_json": str(TARGET_JSON),
    "output_scene": str(OUT_SCENE),
    "right_root": RIGHT_ROOT,
    "right_tool0": RIGHT_TOOL0,
    "treatment_tip": TREATMENT_TIP,
    "joint_unit": "radian",
    "target": target,
    "start_pose": start_pose,
    "best_pose": best_pose,
    "start_tool0": start_eval["tool0"],
    "start_treatment_tip": start_eval["treatment_tip"],
    "best_tool0": best_eval["tool0"],
    "best_treatment_tip": best_eval["treatment_tip"],
    "final_tool0": final_tool0,
    "final_treatment_tip": final_tip,
    "start_distance_to_approach": start_eval["distance_to_approach"],
    "start_distance_to_treat": start_eval["distance_to_treat"],
    "best_distance_to_approach": best_eval["distance_to_approach"],
    "best_distance_to_treat": best_eval["distance_to_treat"],
    "final_distance_to_approach": final_d_app,
    "final_distance_to_treat": final_d_treat,
    "final_score": final_score,
    "num_candidates": len(evaluations),
    "top_10": top_10,
}

write_json(OUT_JSON, result)

print("[FINAL] best_pose:", best_pose)
print("[FINAL] final_tip:", final_tip)
print("[FINAL] final_d_app:", final_d_app)
print("[FINAL] final_d_treat:", final_d_treat)
print("[JSON]", OUT_JSON)
print("[SCENE]", OUT_SCENE)
print("[DONE]")

simulation_app.close()