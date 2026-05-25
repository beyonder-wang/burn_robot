import argparse
import sys
from pathlib import Path

# ============================================================
# 确保可以从项目根目录导入 modules/
# ============================================================

ROOT = Path("/nvme-ssd/wangboyu/burn_robot_mvp")
sys.path.insert(0, str(ROOT))

from modules.vision_burn_detector import detect_burn_wounds


DEFAULT_DETECTION_DIR = ROOT / "outputs" / "scene_check" / "detection"

DEFAULT_OUTPUT_IMAGE = ROOT / "outputs" / "detection_result.png"
DEFAULT_OUTPUT_JSON = ROOT / "outputs" / "detection_result.json"
DEFAULT_OUTPUT_MASK = ROOT / "outputs" / "detection_debug_mask.png"


def find_latest_detection_image():
    candidates = sorted(DEFAULT_DETECTION_DIR.glob("rgb_*.png"))

    if not candidates:
        raise FileNotFoundError(
            f"No detection images found in {DEFAULT_DETECTION_DIR}. "
            f"Run this first:\n"
            f"CAPTURE_VIEW=detection bash scripts/run_capture_scene.sh"
        )

    return candidates[-1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--image",
        type=str,
        default=None,
        help="Input detection image. If not provided, use latest rgb_*.png in outputs/scene_check/detection.",
    )
    parser.add_argument(
        "--min-area",
        type=int,
        default=500,
        help="Minimum connected component area in pixels.",
    )

    args = parser.parse_args()

    if args.image is None:
        input_image = find_latest_detection_image()
    else:
        input_image = Path(args.image)

    print("=" * 80)
    print("[RUN_DETECTION] Project root:", ROOT)
    print("[RUN_DETECTION] Input image :", input_image)
    print("[RUN_DETECTION] Min area    :", args.min_area)
    print("=" * 80)

    detect_burn_wounds(
        image_path=input_image,
        output_image_path=DEFAULT_OUTPUT_IMAGE,
        output_json_path=DEFAULT_OUTPUT_JSON,
        output_mask_path=DEFAULT_OUTPUT_MASK,
        min_area=args.min_area,
    )


if __name__ == "__main__":
    main()
