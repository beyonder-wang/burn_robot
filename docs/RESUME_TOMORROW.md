# Resume Tomorrow - Burn Robot MVP

## Project folder
cd /nvme-ssd/wangboyu/burn_robot_mvp

## Current stage
We are in presentation-oriented stage.

Completed:
- Isaac Sim scene
- UR5e robot scene
- end effector v0
- TreatmentTip IK V2 result
- trajectory animation frames
- GIF generated successfully

## Important files

Main project:
- /nvme-ssd/wangboyu/burn_robot_mvp

Current useful outputs:
- outputs/treatment_tip_ik_v2/treatment_tip_ik_v2.json
- outputs/burn_robot_scene_treatment_tip_ik_v2.usda
- outputs/trajectory_animation_v1/trajectory_animation_v1.json
- outputs/trajectory_animation_v1/trajectory_overview.gif
- outputs/trajectory_animation_v1/overview/frame_0000.png ... frame_0139.png

Current scripts:
- scripts/treatment_tip_ik_v2.py
- scripts/run_treatment_tip_ik_v2.sh
- scripts/make_video_from_frames.py
- scripts/capture_scene.py

## Current issue
GIF was generated successfully, but the view is too close and not ideal for PPT.
MP4 generation had codec/color issues.
Tomorrow we should:
1. First improve the camera distance / overview view.
2. Regenerate trajectory frames.
3. Export GIF first.
4. If needed, export MP4 using safer settings.

## Tomorrow start commands

cd /nvme-ssd/wangboyu/burn_robot_mvp

cat docs/RESUME_TOMORROW.md

ls -lh outputs/trajectory_animation_v1/trajectory_overview.gif
ls outputs/trajectory_animation_v1/overview | head

## Suggested next goal
Generate a cleaner presentation-style animation:
- wider camera
- less occlusion
- show whole robot + bed + target
- 10-15 seconds
- GIF for PPT first, MP4 optional
