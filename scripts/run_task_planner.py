import sys
from pathlib import Path

ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
sys.path.insert(0, str(ROOT))

from modules.task_planner import TaskPlannerV1


WORLD_TARGETS = ROOT / "outputs" / "world_targets.json"
OUTPUT_JSON = ROOT / "outputs" / "task_plan.json"


def main():
    print("=" * 80)
    print("[RUN_TASK_PLANNER]")
    print("[Input] ", WORLD_TARGETS)
    print("[Output]", OUTPUT_JSON)
    print("=" * 80)

    planner = TaskPlannerV1(world_targets_path=WORLD_TARGETS)
    planner.plan(output_json_path=OUTPUT_JSON)


if __name__ == "__main__":
    main()
