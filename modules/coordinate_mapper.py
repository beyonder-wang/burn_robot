import json
from pathlib import Path

from pxr import Usd, UsdGeom


class CoordinateMapperV1:
    """
    CoordinateMapperV1

    当前版本采用稳定 MVP 方案：
    - 视觉模块负责判断图像里检测到了哪些创面类别
    - 坐标模块不做复杂相机反投影
    - 直接读取 USD 场景中对应 Wound Prim 的世界坐标

    优点：
    - 稳定
    - 不受像素误差影响
    - 适合先打通完整工程闭环

    后续升级方向：
    - 使用相机内参/外参
    - 使用像素中心点 + 床面平面约束
    - 从 2D pixel center 反投影到 3D world position
    """

    CLASS_TO_PRIM = {
        "mild": "/World/Wound_Mild",
        "moderate": "/World/Wound_Moderate",
        "severe": "/World/Wound_Severe",
    }

    def __init__(self, scene_path):
        self.scene_path = Path(scene_path)

        if not self.scene_path.exists():
            raise FileNotFoundError(f"Scene file not found: {self.scene_path}")

        self.stage = Usd.Stage.Open(str(self.scene_path))

        if self.stage is None:
            raise RuntimeError(f"Failed to open USD stage: {self.scene_path}")

        self.bbox_cache = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(),
            ["default", "render", "proxy"]
        )

    def get_prim_world_center(self, prim_path):
        prim = self.stage.GetPrimAtPath(prim_path)

        if not prim or not prim.IsValid():
            raise ValueError(f"Invalid prim path: {prim_path}")

        bound = self.bbox_cache.ComputeWorldBound(prim)
        box = bound.ComputeAlignedBox()

        min_pt = box.GetMin()
        max_pt = box.GetMax()

        center = [
            float((min_pt[0] + max_pt[0]) / 2.0),
            float((min_pt[1] + max_pt[1]) / 2.0),
            float((min_pt[2] + max_pt[2]) / 2.0),
        ]

        size = [
            float(max_pt[0] - min_pt[0]),
            float(max_pt[1] - min_pt[1]),
            float(max_pt[2] - min_pt[2]),
        ]

        return {
            "prim_path": prim_path,
            "world_center": center,
            "world_bbox_min": [float(min_pt[0]), float(min_pt[1]), float(min_pt[2])],
            "world_bbox_max": [float(max_pt[0]), float(max_pt[1]), float(max_pt[2])],
            "world_size": size,
        }

    def map_detection_to_world(self, detection_json_path, output_json_path):
        detection_json_path = Path(detection_json_path)
        output_json_path = Path(output_json_path)

        if not detection_json_path.exists():
            raise FileNotFoundError(f"Detection json not found: {detection_json_path}")

        with open(detection_json_path, "r", encoding="utf-8") as f:
            detection_result = json.load(f)

        targets = []

        for det in detection_result.get("detections", []):
            cls = det.get("class")

            if cls not in self.CLASS_TO_PRIM:
                print(f"[WARN] Unknown class skipped: {cls}")
                continue

            prim_path = self.CLASS_TO_PRIM[cls]
            world_info = self.get_prim_world_center(prim_path)

            # 机械臂接近点：在创面中心上方留出一定安全高度
            treatment_center = world_info["world_center"]
            approach_height = 0.18
            approach_position = [
                treatment_center[0],
                treatment_center[1],
                treatment_center[2] + approach_height,
            ]

            targets.append({
                "class": cls,
                "source_detection": {
                    "bbox_pixel": det.get("bbox_pixel"),
                    "center_pixel": det.get("center_pixel"),
                    "area_pixel": det.get("area_pixel"),
                    "confidence": det.get("confidence"),
                },
                "usd_prim_path": prim_path,
                "world_center": treatment_center,
                "approach_position": approach_position,
                "approach_height": approach_height,
                "world_bbox_min": world_info["world_bbox_min"],
                "world_bbox_max": world_info["world_bbox_max"],
                "world_size": world_info["world_size"],
            })

        # 处理优先级：重度 > 中度 > 轻度
        priority = {
            "severe": 0,
            "moderate": 1,
            "mild": 2,
        }

        targets.sort(key=lambda x: priority.get(x["class"], 99))

        result = {
            "scene_path": str(self.scene_path),
            "detection_json": str(detection_json_path),
            "mapper": "CoordinateMapperV1_usd_prim_ground_truth",
            "num_targets": len(targets),
            "targets": targets,
        }

        output_json_path.parent.mkdir(parents=True, exist_ok=True)

        with open(output_json_path, "w", encoding="utf-8") as f:
            json.dump(result, f, indent=2, ensure_ascii=False)

        print("[OK] World targets saved to:", output_json_path)
        print(json.dumps(result, indent=2, ensure_ascii=False))

        return result
