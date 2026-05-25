# Scene Contract v0.7

## Stable Prim Paths

The following prim paths should not be renamed:

- /World/MedicalBed
- /World/SkinPatch
- /World/Wound_Mild
- /World/Wound_Moderate
- /World/Wound_Severe
- /World/ToolTray
- /World/MedicalMonitor
- /World/TreatmentLamp

## Stable Capture Views

The following capture views are used by downstream modules:

- overview: used for report and demo screenshots
- closeup: used for visual explanation
- detection: used for burn wound detection

## Allowed Scene Changes

- improve materials
- adjust colors
- add medical equipment
- add props
- improve lighting
- improve camera aesthetics

## Restricted Scene Changes

- do not rename wound prims
- do not remove SkinPatch
- do not drastically move wound positions
- do not change detection view unless detector thresholds are updated
- do not move UR5e bases before motion module is updated