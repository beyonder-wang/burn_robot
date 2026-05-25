import json
from pathlib import Path

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp

simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting"
})

from pxr import Usd, UsdGeom


ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
CONFIG_PATH = ROOT / "configs" / "robot_config.json"
TASK_PLAN_PATH = ROOT / "outputs" / "task_plan.json"
OUT_JSON = ROOT / "outputs" / "robot_config_validation.json"


def vec_distance(a, b):
    return float(sum((a[i] - b[i]) ** 2 for i in range(3)) ** 0.5)


def get_world_position(stage, prim_path):
    prim = stage.GetPrimAtPath(prim_path)

    if not prim or not prim.IsValid():
        return None

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    mat = cache.GetLocalToWorldTransform(prim)
    t = mat.ExtractTranslation()

    return [float(t[0]), float(t[1]), float(t[2])]


def check_path(stage, path):
    prim = stage.GetPrimAtPath(path)
    return bool(prim and prim.IsValid())


def main():
    print("=" * 80)
    print("[VALIDATE_ROBOT_CONFIG]")
    print("[Config]", CONFIG_PATH)
    print("=" * 80)

    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    scene_path = Path(config["scene_path"])

    if not scene_path.exists():
        raise FileNotFoundError(scene_path)

    stage = Usd.Stage.Open(str(scene_path))
    if stage is None:
        raise RuntimeError(f"Failed to open scene: {scene_path}")

    validation = {
        "scene_path": str(scene_path),
        "config_path": str(CONFIG_PATH),
        "arms": {}
    }

    for arm_key in ["right_arm", "left_arm"]:
        arm = config[arm_key]

        print()
        print(f"========== {arm_key} ==========")

        arm_result = {
            "root_path": arm["root_path"],
            "end_effector_path": arm["end_effector_path"],
            "root_valid": check_path(stage, arm["root_path"]),
            "end_effector_valid": check_path(stage, arm["end_effector_path"]),
            "flange_valid": check_path(stage, arm["flange_path"]),
            "wrist_3_link_valid": check_path(stage, arm["wrist_3_link_path"]),
            "joint_validity": {},
            "world_positions": {}
        }

        for p_name in ["root_path", "end_effector_path", "flange_path", "wrist_3_link_path"]:
            p = arm[p_name]
            valid = check_path(stage, p)
            pos = get_world_position(stage, p) if valid else None

            arm_result["world_positions"][p_name] = {
                "path": p,
                "valid": valid,
                "world_position": pos
            }

            print(f"{p_name}:")
            print("  path :", p)
            print("  valid:", valid)
            print("  pos  :", pos)

        print("Joints:")

        for joint_name in arm["joint_order"]:
            joint_path = arm["joint_paths"][joint_name]
            valid = check_path(stage, joint_path)

            arm_result["joint_validity"][joint_name] = {
                "path": joint_path,
                "valid": valid
            }

            print(f"  {joint_name}: {valid} | {joint_path}")

        validation["arms"][arm_key] = arm_result

    if TASK_PLAN_PATH.exists():
        task_plan = json.loads(TASK_PLAN_PATH.read_text(encoding="utf-8"))
        selected = task_plan["selected_target"]
        right_approach = task_plan["arm_assignment"]["right_arm"]["waypoints"][0]["position"]
        right_treat = None

        for wp in task_plan["arm_assignment"]["right_arm"]["waypoints"]:
            if wp["name"] == "treat":
                right_treat = wp["position"]

        right_ee = validation["arms"]["right_arm"]["world_positions"]["end_effector_path"]["world_position"]
        left_ee = validation["arms"]["left_arm"]["world_positions"]["end_effector_path"]["world_position"]

        validation["task_plan_check"] = {
            "selected_target_class": selected["class"],
            "selected_target_world_center": selected["world_center"],
            "right_approach_position": right_approach,
            "right_treat_position": right_treat,
            "right_ee_to_approach_distance": vec_distance(right_ee, right_approach) if right_ee else None,
            "right_ee_to_treat_distance": vec_distance(right_ee, right_treat) if right_ee and right_treat else None,
            "left_ee_world_position": left_ee,
            "right_ee_world_position": right_ee
        }

        print()
        print("========== Task target check ==========")
        print("selected_target_class:", selected["class"])
        print("selected_target_world_center:", selected["world_center"])
        print("right_approach_position:", right_approach)
        print("right_treat_position:", right_treat)
        print("right_ee_world_position:", right_ee)
        print("right_ee_to_approach_distance:", validation["task_plan_check"]["right_ee_to_approach_distance"])
        print("right_ee_to_treat_distance:", validation["task_plan_check"]["right_ee_to_treat_distance"])

    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(validation, indent=2, ensure_ascii=False), encoding="utf-8")

    print()
    print("[OK] Validation saved to:", OUT_JSON)

    simulation_app.close()


if __name__ == "__main__":
    main()
