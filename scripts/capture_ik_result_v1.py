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
IK_RESULT_PATH = ROOT / "outputs" / "numerical_ik_v1.json"

OUT_ROOT = ROOT / "outputs" / "numerical_ik_v1_recapture"


def apply_pose(world, arm, pose, steps=120):
    pose = np.array(pose, dtype=np.float32)

    action = ArticulationAction(
        joint_positions=pose,
        joint_indices=np.arange(len(pose)),
    )

    for _ in range(steps):
        arm.apply_action(action)
        world.step(render=True)


def add_capture_lights(stage):
    for p in ["/World/IKCaptureDomeLight", "/World/IKCaptureSunLight"]:
        prim = stage.GetPrimAtPath(p)
        if prim and prim.IsValid():
            stage.RemovePrim(p)

    dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/IKCaptureDomeLight"))
    dome.CreateIntensityAttr(160.0)
    dome.CreateColorAttr(Gf.Vec3f(0.96, 0.98, 1.0))

    sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/IKCaptureSunLight"))
    sun.CreateIntensityAttr(260.0)
    sun.CreateAngleAttr(0.7)


def capture_view(name, position, look_at, focal_length):
    out_dir = OUT_ROOT / name
    out_dir.mkdir(parents=True, exist_ok=True)

    camera = rep.create.camera(
        position=position,
        look_at=look_at,
        focal_length=focal_length,
    )

    render_product = rep.create.render_product(camera, (1280, 720))

    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(
        output_dir=str(out_dir),
        rgb=True,
    )
    writer.attach([render_product])

    for _ in range(12):
        rep.orchestrator.step()
        simulation_app.update()
        time.sleep(0.03)

    writer.detach()

    print(f"[OK] captured {name} -> {out_dir}")


def main():
    print("=" * 80)
    print("[CAPTURE IK RESULT V1]")
    print("=" * 80)

    if OUT_ROOT.exists():
        shutil.rmtree(OUT_ROOT)
    OUT_ROOT.mkdir(parents=True, exist_ok=True)

    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    presets = json.loads(PRESET_PATH.read_text(encoding="utf-8"))
    ik = json.loads(IK_RESULT_PATH.read_text(encoding="utf-8"))

    right_root = config["right_arm"]["root_path"]
    left_root = config["left_arm"]["root_path"]

    right_pose = ik["best_pose"]
    left_pose = presets["left_arm"]["observe_ready_pose"]

    print("[Scene]", SCENE_PATH)
    print("[Right pose]", right_pose)
    print("[Left pose]", left_pose)

    ctx = omni.usd.get_context()
    ctx.open_stage(str(SCENE_PATH))

    for _ in range(180):
        simulation_app.update()

    stage = ctx.get_stage()
    if stage is None:
        raise RuntimeError("Stage is None.")

    add_capture_lights(stage)

    world = World(stage_units_in_meters=1.0)

    right_arm = Articulation(
        prim_path=right_root,
        name="right_arm_ik_recapture",
    )

    left_arm = Articulation(
        prim_path=left_root,
        name="left_arm_ik_recapture",
    )

    world.scene.add(right_arm)
    world.scene.add(left_arm)

    world.reset()

    for _ in range(100):
        world.step(render=True)

    try:
        right_arm.initialize()
        left_arm.initialize()
    except Exception as e:
        print("[WARN] initialize failed:", repr(e))

    for _ in range(80):
        world.step(render=True)

    apply_pose(world, left_arm, left_pose, steps=180)
    apply_pose(world, right_arm, right_pose, steps=260)

    for _ in range(100):
        world.step(render=True)

    # 稳定总览视角
    capture_view(
        name="overview",
        position=(1.70, -2.20, 1.35),
        look_at=(0.10, 0.0, 0.95),
        focal_length=32,
    )

    # 右臂接近创面视角，避免原 closeup 灰屏
    capture_view(
        name="right_tool_check",
        position=(0.95, -1.05, 1.42),
        look_at=(0.22, 0.0, 1.12),
        focal_length=55,
    )

    # 创面上方俯视视角，用来确认 tool0 和创面区域的相对位置
    capture_view(
        name="wound_top",
        position=(0.25, -0.35, 2.05),
        look_at=(0.22, 0.0, 1.05),
        focal_length=75,
    )

    print("=" * 80)
    print("[DONE] Recapture finished.")
    print("Open these images:")
    print("outputs/numerical_ik_v1_recapture/overview/rgb_0007.png")
    print("outputs/numerical_ik_v1_recapture/right_tool_check/rgb_0007.png")
    print("outputs/numerical_ik_v1_recapture/wound_top/rgb_0007.png")
    print("=" * 80)

    simulation_app.close()


if __name__ == "__main__":
    main()
