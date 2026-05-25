import json
from pathlib import Path

from pxr import Usd, UsdGeom, Gf


class MotionDemoVisualizerV1:
    """
    MotionDemoVisualizerV1 clean version

    作用：
    - 读取 task_plan.json
    - 在场景中添加简洁的目标点、路径线、喷头、喷雾示意
    - 不做真实 IK，不移动真实 UR5e
    """

    DEMO_ROOT = "/World/MotionDemoV1"

    def __init__(self, scene_path, task_plan_path, output_scene_path):
        self.scene_path = Path(scene_path)
        self.task_plan_path = Path(task_plan_path)
        self.output_scene_path = Path(output_scene_path)

        if not self.scene_path.exists():
            raise FileNotFoundError(f"Scene not found: {self.scene_path}")

        if not self.task_plan_path.exists():
            raise FileNotFoundError(f"Task plan not found: {self.task_plan_path}")

        with open(self.task_plan_path, "r", encoding="utf-8") as f:
            self.task_plan = json.load(f)

        self.stage = Usd.Stage.Open(str(self.scene_path))
        if self.stage is None:
            raise RuntimeError(f"Failed to open stage: {self.scene_path}")

    def set_xform(self, prim, translate=(0, 0, 0), rotate=(0, 0, 0), scale=(1, 1, 1)):
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
        xf.AddRotateXYZOp().Set(Gf.Vec3f(*rotate))
        xf.AddScaleOp().Set(Gf.Vec3f(*scale))

    def set_color(self, prim, color):
        gprim = UsdGeom.Gprim(prim)
        gprim.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    def remove_if_exists(self, path):
        prim = self.stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            self.stage.RemovePrim(path)
            print("[REMOVE]", path)

    def add_sphere(self, path, position, radius, color):
        sphere = UsdGeom.Sphere.Define(self.stage, path)
        sphere.CreateRadiusAttr(radius)
        prim = sphere.GetPrim()
        self.set_xform(prim, translate=position)
        self.set_color(prim, color)
        return prim

    def add_box(self, path, size, position, color, rotate=(0, 0, 0)):
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.CreateSizeAttr(1.0)
        prim = cube.GetPrim()
        self.set_xform(prim, translate=position, rotate=rotate, scale=size)
        self.set_color(prim, color)
        return prim

    def add_curve(self, path, points, color, width=0.01):
        curve = UsdGeom.BasisCurves.Define(self.stage, path)
        curve.CreateTypeAttr().Set(UsdGeom.Tokens.linear)
        curve.CreateCurveVertexCountsAttr([len(points)])
        curve.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
        curve.CreateWidthsAttr([width for _ in points])

        prim = curve.GetPrim()
        self.set_color(prim, color)
        return prim

    def build(self):
        self.remove_if_exists(self.DEMO_ROOT)
        UsdGeom.Xform.Define(self.stage, self.DEMO_ROOT)

        selected = self.task_plan["selected_target"]
        arm_assignment = self.task_plan["arm_assignment"]

        target_cls = selected["class"]
        target_center = selected["world_center"]

        print("[DEMO] Selected target:", target_cls)
        print("[DEMO] Target center:", target_center)

        target_color = {
            "mild": (1.0, 0.85, 0.0),
            "moderate": (1.0, 0.20, 0.0),
            "severe": (0.35, 0.05, 0.02),
        }.get(target_cls, (1.0, 0.0, 0.0))

        # ============================================================
        # 1. 目标创面中心：小球，不要太大
        # ============================================================

        self.add_sphere(
            f"{self.DEMO_ROOT}/SelectedTargetCenter",
            position=[target_center[0], target_center[1], target_center[2] + 0.025],
            radius=0.018,
            color=target_color,
        )

        # ============================================================
        # 2. 右臂路径：只画一条干净路径线
        # ============================================================

        right_waypoints = arm_assignment["right_arm"]["waypoints"]

        # 去掉重复点，例如 descend 和 treat 可能位置完全一样
        clean_points = []
        clean_names = []

        for wp in right_waypoints:
            pos = wp["position"]
            name = wp["name"]

            if not clean_points:
                clean_points.append(pos)
                clean_names.append(name)
            else:
                prev = clean_points[-1]
                dist = (
                    (pos[0] - prev[0]) ** 2
                    + (pos[1] - prev[1]) ** 2
                    + (pos[2] - prev[2]) ** 2
                ) ** 0.5

                if dist > 0.015:
                    clean_points.append(pos)
                    clean_names.append(name)

        # 路径线：从 approach 到 descend/treat 再到 retreat
        if len(clean_points) >= 2:
            self.add_curve(
                f"{self.DEMO_ROOT}/RightArmTreatmentPath",
                points=clean_points,
                color=(1.0, 0.05, 0.05),
                width=0.010,
            )

        # 只标记 approach 和 treat，不再给每个点都堆球
        for name, pos in zip(clean_names, clean_points):
            if name == "approach":
                self.add_sphere(
                    f"{self.DEMO_ROOT}/ApproachPoint",
                    position=pos,
                    radius=0.018,
                    color=(0.0, 0.65, 1.0),
                )
            elif name in ["descend", "treat"]:
                self.add_sphere(
                    f"{self.DEMO_ROOT}/TreatmentPoint",
                    position=pos,
                    radius=0.016,
                    color=(1.0, 0.05, 0.05),
                )
            elif name == "retreat":
                self.add_sphere(
                    f"{self.DEMO_ROOT}/RetreatPoint",
                    position=pos,
                    radius=0.016,
                    color=(0.0, 0.9, 0.35),
                )

        # ============================================================
        # 3. 喷头：小型黑色喷头，不再像人形柱子
        # ============================================================

        treat_wp = None
        for wp in right_waypoints:
            if wp["name"] == "treat":
                treat_wp = wp
                break

        if treat_wp is not None:
            treat_pos = treat_wp["position"]

            nozzle_pos = [
                treat_pos[0],
                treat_pos[1],
                treat_pos[2] + 0.075,
            ]

            self.add_box(
                f"{self.DEMO_ROOT}/SprayNozzle",
                size=(0.025, 0.025, 0.080),
                position=nozzle_pos,
                color=(0.06, 0.06, 0.07),
            )

            # 喷雾中心线
            self.add_curve(
                f"{self.DEMO_ROOT}/SprayDirectionLine",
                points=[
                    nozzle_pos,
                    [target_center[0], target_center[1], target_center[2] + 0.025],
                ],
                color=(0.20, 0.80, 1.0),
                width=0.006,
            )

            # 更小、更分散的喷雾点
            spray_offsets = [
                (0.000, 0.000),
                (0.010, 0.000),
                (-0.010, 0.000),
                (0.000, 0.010),
                (0.000, -0.010),
            ]

            for i, (ox, oy) in enumerate(spray_offsets):
                alpha = 0.58 + i * 0.06

                p = [
                    nozzle_pos[0] * (1 - alpha) + target_center[0] * alpha + ox,
                    nozzle_pos[1] * (1 - alpha) + target_center[1] * alpha + oy,
                    nozzle_pos[2] * (1 - alpha) + (target_center[2] + 0.025) * alpha,
                ]

                self.add_sphere(
                    f"{self.DEMO_ROOT}/SprayMist_{i}",
                    position=p,
                    radius=0.006,
                    color=(0.25, 0.85, 1.0),
                )

        # ============================================================
        # 4. 左臂观察点：只保留小蓝点和细线
        # ============================================================

        left_waypoints = arm_assignment["left_arm"]["waypoints"]

        if left_waypoints:
            observe_pos = left_waypoints[0]["position"]

            self.add_sphere(
                f"{self.DEMO_ROOT}/LeftArmObservePoint",
                position=observe_pos,
                radius=0.018,
                color=(0.2, 0.2, 1.0),
            )

            self.add_curve(
                f"{self.DEMO_ROOT}/LeftArmObservationLine",
                points=[
                    observe_pos,
                    [target_center[0], target_center[1], target_center[2] + 0.025],
                ],
                color=(0.2, 0.2, 1.0),
                width=0.006,
            )

        # ============================================================
        # 5. 所有创面中心小标记
        # ============================================================

        for item in self.task_plan["target_priority_order"]:
            cls = item["class"]
            center = item["world_center"]

            color = {
                "mild": (1.0, 0.85, 0.0),
                "moderate": (1.0, 0.25, 0.0),
                "severe": (0.35, 0.05, 0.02),
            }.get(cls, (1.0, 1.0, 1.0))

            self.add_sphere(
                f"{self.DEMO_ROOT}/AllTarget_{cls}",
                position=[center[0], center[1], center[2] + 0.035],
                radius=0.012,
                color=color,
            )

        self.output_scene_path.parent.mkdir(parents=True, exist_ok=True)
        self.stage.GetRootLayer().Export(str(self.output_scene_path))

        print("[OK] Motion demo scene saved to:", self.output_scene_path)


def build_motion_demo(scene_path, task_plan_path, output_scene_path):
    visualizer = MotionDemoVisualizerV1(
        scene_path=scene_path,
        task_plan_path=task_plan_path,
        output_scene_path=output_scene_path,
    )
    visualizer.build()
