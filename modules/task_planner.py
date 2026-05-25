import json
from pathlib import Path


class TaskPlannerV1:
    """
    TaskPlannerV1

    输入:
    - world_targets.json

    输出:
    - task_plan.json

    当前策略:
    - 优先处理 severe
    - 如果没有 severe，则处理 moderate
    - 如果没有 moderate，则处理 mild
    - 右机械臂执行主要治疗动作
    - 左机械臂执行观察/辅助动作
    """

    PRIORITY = {
        "severe": 0,
        "moderate": 1,
        "mild": 2,
    }

    TREATMENT_POLICY = {
        "mild": {
            "treatment_type": "light_spray",
            "tool": "spray_nozzle",
            "duration_sec": 1.5,
            "descend_offset": 0.08,
            "description": "Light spray treatment for mild burn area."
        },
        "moderate": {
            "treatment_type": "spray_and_inspect",
            "tool": "spray_nozzle",
            "duration_sec": 2.5,
            "descend_offset": 0.07,
            "description": "Moderate spray treatment with short inspection."
        },
        "severe": {
            "treatment_type": "spray_and_cover",
            "tool": "spray_nozzle_and_dressing_pad",
            "duration_sec": 4.0,
            "descend_offset": 0.06,
            "description": "Priority treatment for severe burn, spray first and prepare dressing coverage."
        },
    }

    def __init__(self, world_targets_path):
        self.world_targets_path = Path(world_targets_path)

        if not self.world_targets_path.exists():
            raise FileNotFoundError(f"world_targets.json not found: {self.world_targets_path}")

        with open(self.world_targets_path, "r", encoding="utf-8") as f:
            self.world_targets = json.load(f)

    def select_primary_target(self):
        targets = self.world_targets.get("targets", [])

        if not targets:
            raise ValueError("No targets found in world_targets.json")

        sorted_targets = sorted(
            targets,
            key=lambda t: self.PRIORITY.get(t.get("class"), 99)
        )

        return sorted_targets[0], sorted_targets

    def make_waypoints(self, target):
        cls = target["class"]
        policy = self.TREATMENT_POLICY[cls]

        world_center = target["world_center"]
        approach_position = target["approach_position"]

        descend_offset = policy["descend_offset"]

        treatment_position = [
            world_center[0],
            world_center[1],
            world_center[2] + descend_offset,
        ]

        retreat_position = [
            approach_position[0],
            approach_position[1],
            approach_position[2] + 0.06,
        ]

        waypoints = [
            {
                "name": "approach",
                "position": approach_position,
                "description": "Move above the target wound with safe height."
            },
            {
                "name": "descend",
                "position": treatment_position,
                "description": "Descend close to the wound surface."
            },
            {
                "name": "treat",
                "position": treatment_position,
                "duration_sec": policy["duration_sec"],
                "description": policy["description"]
            },
            {
                "name": "retreat",
                "position": retreat_position,
                "description": "Move upward after treatment."
            }
        ]

        return waypoints

    def plan(self, output_json_path):
        output_json_path = Path(output_json_path)

        primary_target, all_targets_sorted = self.select_primary_target()
        cls = primary_target["class"]
        policy = self.TREATMENT_POLICY[cls]

        right_arm_waypoints = self.make_waypoints(primary_target)

        result = {
            "planner": "TaskPlannerV1_priority_rule_based",
            "input_world_targets": str(self.world_targets_path),
            "num_targets": len(all_targets_sorted),

            "target_priority_order": [
                {
                    "class": t["class"],
                    "world_center": t["world_center"],
                    "approach_position": t["approach_position"],
                    "usd_prim_path": t["usd_prim_path"]
                }
                for t in all_targets_sorted
            ],

            "selected_target": {
                "class": primary_target["class"],
                "usd_prim_path": primary_target["usd_prim_path"],
                "world_center": primary_target["world_center"],
                "approach_position": primary_target["approach_position"],
                "source_detection": primary_target["source_detection"],
            },

            "treatment_policy": policy,

            "arm_assignment": {
                "right_arm": {
                    "role": "main_treatment_arm",
                    "action": policy["treatment_type"],
                    "tool": policy["tool"],
                    "waypoints": right_arm_waypoints,
                },
                "left_arm": {
                    "role": "assistant_or_observation_arm",
                    "action": "observe_and_keep_safe_distance",
                    "tool": "camera_or_assistant_tool",
                    "waypoints": [
                        {
                            "name": "observe",
                            "position": [
                                primary_target["world_center"][0] - 0.25,
                                primary_target["world_center"][1] + 0.22,
                                primary_target["world_center"][2] + 0.28,
                            ],
                            "description": "Assistant arm observes the treatment area from a safe offset."
                        }
                    ]
                }
            },

            "safety_constraints": {
                "min_height_above_wound": 0.06,
                "approach_height": primary_target["approach_height"],
                "avoid_contact_with_bed_rails": True,
                "avoid_collision_between_arms": True,
                "speed_mode": "slow_demo_motion"
            }
        }

        output_json_path.parent.mkdir(parents=True, exist_ok=True)

        with open(output_json_path, "w", encoding="utf-8") as f:
            json.dump(result, f, indent=2, ensure_ascii=False)

        print("[OK] Task plan saved to:", output_json_path)
        print(json.dumps(result, indent=2, ensure_ascii=False))

        return result
