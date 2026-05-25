import sys
from pathlib import Path

ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
sys.path.insert(0, str(ROOT))

from modules.motion_demo_visualizer import build_motion_demo


SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
TASK_PLAN_PATH = ROOT / "outputs" / "task_plan.json"
OUTPUT_SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_motion_demo_v1.usda"


def main():
    print("=" * 80)
    print("[RUN_MOTION_DEMO_VISUALIZER]")
    print("[Scene]    ", SCENE_PATH)
    print("[TaskPlan] ", TASK_PLAN_PATH)
    print("[Output]   ", OUTPUT_SCENE_PATH)
    print("=" * 80)

    build_motion_demo(
        scene_path=SCENE_PATH,
        task_plan_path=TASK_PLAN_PATH,
        output_scene_path=OUTPUT_SCENE_PATH,
    )


if __name__ == "__main__":
    main()
