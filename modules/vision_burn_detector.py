import json
from pathlib import Path
from collections import deque

import numpy as np
from PIL import Image, ImageDraw, ImageFont


class BurnDetectorV1:
    """
    BurnDetectorV1:
    用颜色阈值 + 连通域分析检测仿真场景中的烧伤区域。

    当前版本适用于：
    - 规则色块创面
    - detection 俯视视角
    - mild / moderate / severe 三类

    后续可以替换为 YOLO-seg / U-Net，但输出 JSON 格式保持不变。
    """

    def __init__(self, min_area=500):
        self.min_area = min_area

    def _candidate_mask(self, arr):
        """
        粗略找出“偏红/偏褐”的创面候选区域。
        目的是先把大部分床面、护栏、背景排除。
        """
        arr = arr.astype(np.int16)
        r = arr[:, :, 0]
        g = arr[:, :, 1]
        b = arr[:, :, 2]

        # 创面通常满足：R 明显大于 G/B，且不是纯白/灰色背景
        mask = (
            (r > g + 12) &
            (r > b + 18) &
            (r > 90) &
            (g > 40) &
            (b > 35) &
            ((r - b) > 25)
        )

        return mask

    def _connected_components(self, mask):
        """
        不依赖 OpenCV 的简单连通域分析。
        返回每个连通区域的 bbox、中心点、面积、像素坐标。
        """
        h, w = mask.shape
        visited = np.zeros_like(mask, dtype=bool)
        components = []

        for y in range(h):
            for x in range(w):
                if not mask[y, x] or visited[y, x]:
                    continue

                q = deque()
                q.append((x, y))
                visited[y, x] = True

                xs = []
                ys = []

                while q:
                    cx, cy = q.popleft()
                    xs.append(cx)
                    ys.append(cy)

                    for nx, ny in (
                        (cx + 1, cy),
                        (cx - 1, cy),
                        (cx, cy + 1),
                        (cx, cy - 1),
                    ):
                        if 0 <= nx < w and 0 <= ny < h:
                            if mask[ny, nx] and not visited[ny, nx]:
                                visited[ny, nx] = True
                                q.append((nx, ny))

                area = len(xs)
                if area >= self.min_area:
                    components.append({
                        "pixels_x": np.array(xs),
                        "pixels_y": np.array(ys),
                        "bbox": [int(min(xs)), int(min(ys)), int(max(xs)), int(max(ys))],
                        "center": [int(np.mean(xs)), int(np.mean(ys))],
                        "area": int(area),
                    })

        return components

    def _classify_component(self, arr, comp):
        """
        根据连通域内部平均 RGB 颜色判断创面类别。

        当前仿真图大致规律：
        - mild: 浅粉/浅肉色，G 和 B 较高
        - moderate: 鲜红，R 高，G/B 低
        - severe: 红褐/棕褐，整体更暗，R-G 差距没 moderate 那么极端
        """
        xs = comp["pixels_x"]
        ys = comp["pixels_y"]

        colors = arr[ys, xs, :].astype(np.float32)
        mean_r, mean_g, mean_b = colors.mean(axis=0)

        red_gap_g = mean_r - mean_g
        red_gap_b = mean_r - mean_b
        brightness = (mean_r + mean_g + mean_b) / 3.0

        # mild：浅粉色，G/B 仍然比较高
        if mean_g > 135 and mean_b > 115 and red_gap_g < 80:
            cls = "mild"

        # moderate：更鲜红，R 明显高于 G/B
        elif mean_r > 150 and red_gap_g >= 75 and mean_g < 135:
            cls = "moderate"

        # severe：更偏暗红褐/棕褐
        else:
            cls = "severe"

        return {
            "class": cls,
            "mean_rgb": [round(float(mean_r), 2), round(float(mean_g), 2), round(float(mean_b), 2)],
            "brightness": round(float(brightness), 2),
            "red_gap_g": round(float(red_gap_g), 2),
            "red_gap_b": round(float(red_gap_b), 2),
        }

    def detect(self, image_path):
        image_path = Path(image_path)
        if not image_path.exists():
            raise FileNotFoundError(f"Input image not found: {image_path}")

        img = Image.open(image_path).convert("RGB")
        arr = np.array(img)

        mask = self._candidate_mask(arr)
        components = self._connected_components(mask)

        detections = []

        for comp in components:
            cls_info = self._classify_component(arr, comp)

            x1, y1, x2, y2 = comp["bbox"]
            cx, cy = comp["center"]

            detections.append({
                "class": cls_info["class"],
                "bbox_pixel": [x1, y1, x2, y2],
                "center_pixel": [cx, cy],
                "area_pixel": int(comp["area"]),
                "confidence": 1.0,
                "debug": {
                    "mean_rgb": cls_info["mean_rgb"],
                    "brightness": cls_info["brightness"],
                    "red_gap_g": cls_info["red_gap_g"],
                    "red_gap_b": cls_info["red_gap_b"],
                }
            })

        # 按照画面中从左到右排序，方便检查
        detections.sort(key=lambda d: d["center_pixel"][0])

        return {
            "image": str(image_path),
            "detector": "BurnDetectorV1_color_threshold_connected_components",
            "num_detections": len(detections),
            "detections": detections,
        }

    def save_visualization(self, image_path, result, output_image_path):
        image_path = Path(image_path)
        output_image_path = Path(output_image_path)

        img = Image.open(image_path).convert("RGB")
        draw = ImageDraw.Draw(img)

        color_map = {
            "mild": (255, 220, 0),
            "moderate": (255, 0, 0),
            "severe": (120, 40, 20),
        }

        for det in result["detections"]:
            cls = det["class"]
            x1, y1, x2, y2 = det["bbox_pixel"]
            cx, cy = det["center_pixel"]
            color = color_map.get(cls, (0, 255, 0))

            draw.rectangle([x1, y1, x2, y2], outline=color, width=4)
            draw.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=color)

            label = f"{cls} area={det['area_pixel']}"
            text_y = max(0, y1 - 24)
            draw.rectangle([x1, text_y, x1 + 210, text_y + 22], fill=(0, 0, 0))
            draw.text((x1 + 4, text_y + 3), label, fill=color)

        output_image_path.parent.mkdir(parents=True, exist_ok=True)
        img.save(output_image_path)

    def save_debug_mask(self, image_path, output_mask_path):
        image_path = Path(image_path)
        output_mask_path = Path(output_mask_path)

        img = Image.open(image_path).convert("RGB")
        arr = np.array(img)
        mask = self._candidate_mask(arr)

        mask_img = Image.fromarray((mask.astype(np.uint8) * 255), mode="L")
        output_mask_path.parent.mkdir(parents=True, exist_ok=True)
        mask_img.save(output_mask_path)


def detect_burn_wounds(
    image_path,
    output_image_path,
    output_json_path,
    output_mask_path=None,
    min_area=500,
):
    detector = BurnDetectorV1(min_area=min_area)
    result = detector.detect(image_path)

    detector.save_visualization(
        image_path=image_path,
        result=result,
        output_image_path=output_image_path,
    )

    if output_mask_path is not None:
        detector.save_debug_mask(
            image_path=image_path,
            output_mask_path=output_mask_path,
        )

    output_json_path = Path(output_json_path)
    output_json_path.parent.mkdir(parents=True, exist_ok=True)

    with open(output_json_path, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2, ensure_ascii=False)

    print("[OK] Detection finished.")
    print("[OK] Result image:", output_image_path)
    print("[OK] Result json :", output_json_path)
    if output_mask_path:
        print("[OK] Debug mask  :", output_mask_path)

    print(json.dumps(result, indent=2, ensure_ascii=False))

    return result
