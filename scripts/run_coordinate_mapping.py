import sys
from pathlib import Path

ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
sys.path.insert(0, str(ROOT))

from modules.coordinate_mapper import CoordinateMapperV1


SCENE_PATH = ROOT / "outputs" / "burn_robot_scene_with_ur5e.usda"
DETECTION_JSON = ROOT / "outputs" / "detection_result.json"
OUTPUT_JSON = ROOT / "outputs" / "world_targets.json"


def main():
    print("=" * 80)
    print("[RUN_COORDINATE_MAPPING]")
    print("[Scene]    ", SCENE_PATH)
    print("[Detection]", DETECTION_JSON)
    print("[Output]   ", OUTPUT_JSON)
    print("=" * 80)

    mapper = CoordinateMapperV1(scene_path=SCENE_PATH)
    mapper.map_detection_to_world(
        detection_json_path=DETECTION_JSON,
        output_json_path=OUTPUT_JSON,
    )


if __name__ == "__main__":
    main()
