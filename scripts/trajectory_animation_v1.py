# scripts/trajectory_animation_v1.py
# Trajectory Animation V1
# Use TreatmentTip IK V2 result to generate approach -> treat -> retreat animation frames.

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

import os
import json
import math
from pathlib import Path

import omni
import omni.usd
import omni.timeline

from pxr import UsdGeom, Gf, Sdf


ROOT = Path(os.environ.get("BURN_ROBOT_ROOT", "/workspace/burn_robot_mvp"))

INPUT_SCENE = Path(
    os.environ.get(
        "TRAJ_SCENE",
        str(ROOT / "outputs/burn_robot_scene_with_ur5e_ee_v0.usda"),
    )
)

IK_JSON = Path(
    os.environ.get(
        "IK_JSON",
        str(ROOT / "outputs/treatment_tip_ik_v2/treatment_tip_ik_v2.json"),
    )
)

OUT_ROOT = Path(
    os.environ.get(
        "TRAJ_OUT_ROOT",
        str(ROOT / "outputs/trajectory_animation_v1"),
    )
)

OUT_SCENE = ROOT / "outputs/burn_robot_scene_trajectory_animation_v1_end.usda"

CAPTURE_VIEWS = [
    x.strip()
    for x in os.environ.get("CAPTURE_VIEWS", "overview,tool").split(",")
    if x.strip()
]

FRAME_STRIDE = max(1, int(os.environ.get("FRAME_STRIDE", "1")))
SIM_STEPS_PER_FRAME = max(1, int(os.environ.get("SIM_STEPS_PER_FRAME", "3")))

RIGHT_ROOT = "/World/UR5e_Right_Real"

JOINT_PATHS = [
    f"{RIGHT_ROOT}/base_link_inertia/shoulder_pan_joint",
    f"{RIGHT_ROOT}/shoulder_link/shoulder_lift_joint",
    f"{RIGHT_ROOT}/upper_arm_link/elbow_joint",
    f"{RIGHT_ROOT}/forearm_link/wrist_1_joint",
    f"{RIGHT_ROOT}/wrist_1_link/wrist_2_joint",
    f"{RIGHT_ROOT}/wrist_2_link/wrist_3_joint",
]

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# A safe visible starting pose from previous successful joint preset search.
DEFAULT_START_Q = [1.25, -0.85, 1.15, -1.25, 0.55, 0.20]

DEFAULT_TARGET = [0.2199999999999997, 0.0, 1.049]


def log(msg):
    print(msg, flush=True)


def ensure_dir(path: Path):
    path.mkdir(parents=True, exist_ok=True)


def read_json(path: Path):
    if not path.exists():
        raise FileNotFoundError(f"JSON not found: {path}")
    return json.loads(path.read_text())


def get_nested(d, keys, default=None):
    cur = d
    for k in keys:
        if not isinstance(cur, dict) or k not in cur:
            return default
        cur = cur[k]
    return cur


def normalize_q(q):
    if q is None:
        return None
    if len(q) < 6:
        return None
    return [float(x) for x in q[:6]]


def smoothstep(t):
    t = max(0.0, min(1.0, float(t)))
    return t * t * (3.0 - 2.0 * t)


def lerp(a, b, t):
    s = smoothstep(t)
    return [float(x + (y - x) * s) for x, y in zip(a, b)]


def set_or_create_float_attr(prim, names, value):
    for name in names:
        attr = prim.GetAttribute(name)
        if attr and attr.IsValid():
            attr.Set(float(value))
            return name

    attr = prim.CreateAttribute(names[0], Sdf.ValueTypeNames.Float, False)
    attr.Set(float(value))
    return names[0]


def set_joint_drive_target(stage, joint_path, q_rad):
    prim = stage.GetPrimAtPath(joint_path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"Invalid joint prim: {joint_path}")

    q_deg = math.degrees(float(q_rad))

    target_names = [
        "drive:angular:physics:targetPosition",
        "drive:angular:targetPosition",
        "physics:targetPosition",
        "targetPosition",
    ]

    stiffness_names = [
        "drive:angular:physics:stiffness",
        "drive:angular:stiffness",
    ]

    damping_names = [
        "drive:angular:physics:damping",
        "drive:angular:damping",
    ]

    attr_used = set_or_create_float_attr(prim, target_names, q_deg)

    # Keep the drive strong enough for a clear visual motion.
    set_or_create_float_attr(prim, stiffness_names, 100000.0)
    set_or_create_float_attr(prim, damping_names, 10000.0)

    return attr_used


def set_joint_pose(stage, q):
    if q is None or len(q) < 6:
        raise ValueError("q must be a 6-element joint pose in radians.")

    used_attrs = []
    for joint_path, value in zip(JOINT_PATHS, q):
        used_attrs.append(set_joint_drive_target(stage, joint_path, value))
    return used_attrs


def get_joint_pose_from_stage(stage):
    q = []
    for joint_path in JOINT_PATHS:
        prim = stage.GetPrimAtPath(joint_path)
        if not prim or not prim.IsValid():
            return None

        deg_value = None
        for name in [
            "drive:angular:physics:targetPosition",
            "drive:angular:targetPosition",
            "physics:targetPosition",
            "targetPosition",
        ]:
            attr = prim.GetAttribute(name)
            if attr and attr.IsValid() and attr.Get() is not None:
                deg_value = float(attr.Get())
                break

        if deg_value is None:
            return None

        q.append(math.radians(deg_value))

    return q


def define_camera(stage, name, eye, target, focal_length=35.0):
    cam_path = f"/World/Camera_{name}"
    cam = UsdGeom.Camera.Define(stage, cam_path)
    cam.GetFocalLengthAttr().Set(float(focal_length))
    cam.GetHorizontalApertureAttr().Set(20.955)
    cam.GetVerticalApertureAttr().Set(15.2908)
    cam.GetClippingRangeAttr().Set((0.01, 1000.0))

    eye_v = Gf.Vec3d(float(eye[0]), float(eye[1]), float(eye[2]))
    target_v = Gf.Vec3d(float(target[0]), float(target[1]), float(target[2]))
    up_v = Gf.Vec3d(0.0, 0.0, 1.0)

    view = Gf.Matrix4d(1.0)
    view.SetLookAt(eye_v, target_v, up_v)
    world = view.GetInverse()

    xform = UsdGeom.Xformable(cam.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTransformOp().Set(world)

    return cam_path


def set_viewport_camera(viewport, camera_path):
    if hasattr(viewport, "camera_path"):
        viewport.camera_path = camera_path
        return

    if hasattr(viewport, "set_active_camera"):
        viewport.set_active_camera(camera_path)
        return

    raise RuntimeError("Cannot set active viewport camera.")


def capture_frame(viewport, camera_path, out_path: Path):
    from omni.kit.viewport.utility import capture_viewport_to_file

    ensure_dir(out_path.parent)
    set_viewport_camera(viewport, camera_path)

    for _ in range(2):
        simulation_app.update()

    capture_viewport_to_file(viewport, str(out_path))

    for _ in range(2):
        simulation_app.update()


def build_trajectory(q_start, q_treat):
    q_mid = lerp(q_start, q_treat, 0.55)

    frames = []

    def add_segment(name, a, b, n):
        for i in range(n):
            t = i / max(1, n - 1)
            frames.append(
                {
                    "phase": name,
                    "q": lerp(a, b, t),
                }
            )

    def add_hold(name, q, n):
        for _ in range(n):
            frames.append(
                {
                    "phase": name,
                    "q": list(q),
                }
            )

    add_segment("stage_01_approach", q_start, q_mid, 40)
    add_segment("stage_02_descent", q_mid, q_treat, 35)
    add_hold("stage_03_treat_hold", q_treat, 20)
    add_segment("stage_04_retreat", q_treat, q_start, 45)

    return frames


def main():
    log("========== Trajectory Animation V1 ==========")
    log(f"[ROOT] {ROOT}")
    log(f"[INPUT_SCENE] {INPUT_SCENE}")
    log(f"[IK_JSON] {IK_JSON}")
    log(f"[OUT_ROOT] {OUT_ROOT}")
    log(f"[CAPTURE_VIEWS] {CAPTURE_VIEWS}")
    log(f"[FRAME_STRIDE] {FRAME_STRIDE}")

    if not INPUT_SCENE.exists():
        raise FileNotFoundError(f"Input scene not found: {INPUT_SCENE}")

    if not IK_JSON.exists():
        raise FileNotFoundError(f"IK json not found: {IK_JSON}")

    ensure_dir(OUT_ROOT)

    ik = read_json(IK_JSON)

    q_treat = normalize_q(
        ik.get("best_pose")
        or ik.get("final_pose")
        or ik.get("treat_pose")
        or ik.get("best_q")
        or ik.get("final_q")
    )

    if q_treat is None:
        raise RuntimeError(
            "Cannot find final IK pose in JSON. Expected one of: "
            "best_pose, final_pose, treat_pose, best_q, final_q."
        )

    q_start = normalize_q(
        ik.get("start_pose")
        or ik.get("initial_pose")
        or ik.get("start_q")
        or ik.get("initial_q")
    )

    target_treat = (
        get_nested(ik, ["target", "treat"], None)
        or ik.get("target_treat")
        or ik.get("treat")
        or DEFAULT_TARGET
    )

    target_treat = [float(x) for x in target_treat[:3]]

    log(f"[Q_START_JSON] {q_start}")
    log(f"[Q_TREAT] {q_treat}")
    log(f"[TARGET_TREAT] {target_treat}")

    ctx = omni.usd.get_context()
    ctx.open_stage(str(INPUT_SCENE))

    for _ in range(30):
        simulation_app.update()

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Failed to open USD stage.")

    if q_start is None:
        q_stage = get_joint_pose_from_stage(stage)
        if q_stage is not None:
            q_start = q_stage
            log(f"[Q_START_STAGE] {q_start}")
        else:
            q_start = list(DEFAULT_START_Q)
            log(f"[Q_START_DEFAULT] {q_start}")

    log("========== Validate joint paths ==========")
    for joint_path in JOINT_PATHS:
        prim = stage.GetPrimAtPath(joint_path)
        log(f"[CHECK] {joint_path} valid={bool(prim and prim.IsValid())}")
        if not prim or not prim.IsValid():
            raise RuntimeError(f"Invalid joint path: {joint_path}")

    used_attrs = set_joint_pose(stage, q_start)
    log(f"[DRIVE_ATTRS] {used_attrs}")

    overview_target = [
        float(target_treat[0]),
        float(target_treat[1]),
        float(target_treat[2]),
    ]

    cameras = {
        "overview": define_camera(
            stage,
            "traj_overview",
            eye=[2.20, -3.40, 2.05],
            target=[0.05, -0.05, 0.85],
            focal_length=32.0,
        ),
        "tool": define_camera(
            stage,
            "traj_tool",
            eye=[1.05, -1.35, 1.42],
            target=overview_target,
            focal_length=50.0,
        ),
        "top": define_camera(
            stage,
            "traj_top",
            eye=[target_treat[0], target_treat[1], target_treat[2] + 1.65],
            target=overview_target,
            focal_length=42.0,
        ),
    }

    valid_views = []
    for view_name in CAPTURE_VIEWS:
        if view_name not in cameras:
            log(f"[WARN] Unknown view '{view_name}', skip.")
            continue
        valid_views.append(view_name)

    if not valid_views:
        valid_views = ["overview"]

    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    if viewport is None:
        raise RuntimeError("No active viewport found.")

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()

    for _ in range(80):
        simulation_app.update()

    frames = build_trajectory(q_start, q_treat)

    metadata = {
        "status": "running",
        "input_scene": str(INPUT_SCENE),
        "ik_json": str(IK_JSON),
        "out_scene": str(OUT_SCENE),
        "views": valid_views,
        "joint_names": JOINT_NAMES,
        "joint_paths": JOINT_PATHS,
        "q_start": q_start,
        "q_treat": q_treat,
        "target_treat": target_treat,
        "num_raw_frames": len(frames),
        "frame_stride": FRAME_STRIDE,
        "captured_frames": [],
    }

    log("========== Capture trajectory frames ==========")

    capture_index = 0

    for raw_i, item in enumerate(frames):
        q = item["q"]
        phase = item["phase"]

        set_joint_pose(stage, q)

        for _ in range(SIM_STEPS_PER_FRAME):
            simulation_app.update()

        if raw_i % FRAME_STRIDE != 0:
            continue

        for view_name in valid_views:
            out_png = OUT_ROOT / view_name / f"frame_{capture_index:04d}.png"
            capture_frame(viewport, cameras[view_name], out_png)

        metadata["captured_frames"].append(
            {
                "frame": capture_index,
                "raw_frame": raw_i,
                "phase": phase,
                "q": q,
            }
        )

        if capture_index % 10 == 0:
            log(f"[FRAME] {capture_index:04d} phase={phase}")

        capture_index += 1

    timeline.stop()

    set_joint_pose(stage, q_treat)

    for _ in range(20):
        simulation_app.update()

    stage.GetRootLayer().Export(str(OUT_SCENE))

    metadata["status"] = "success_trajectory_animation_v1"
    metadata["num_captured_frames"] = capture_index

    summary_path = OUT_ROOT / "trajectory_animation_v1.json"
    summary_path.write_text(json.dumps(metadata, indent=2))

    log("========== Finished ==========")
    log(f"[STATUS] {metadata['status']}")
    log(f"[JSON] {summary_path}")
    log(f"[OUT_SCENE] {OUT_SCENE}")
    log(f"[FRAMES] {capture_index}")

    simulation_app.close()


if __name__ == "__main__":
    main()
