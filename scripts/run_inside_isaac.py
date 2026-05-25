import sys
import runpy
import traceback

try:
    from isaacsim import SimulationApp
except Exception:
    from omni.isaac.kit import SimulationApp

if len(sys.argv) < 2:
    print("[ERROR] Usage: run_inside_isaac.py <script_path>")
    raise SystemExit(1)

script_path = sys.argv[1]

print("=" * 80)
print("[ISAAC_WRAPPER] Starting SimulationApp")
print("[ISAAC_WRAPPER] Running:", script_path)
print("=" * 80)

simulation_app = SimulationApp({
    "headless": True,
    "renderer": "RayTracedLighting",
    "width": 960,
    "height": 540,
})

try:
    sys.argv = sys.argv[1:]
    runpy.run_path(script_path, run_name="__main__")
    print("=" * 80)
    print("[ISAAC_WRAPPER] Script finished successfully.")
    print("=" * 80)
except Exception:
    print("=" * 80)
    print("[ISAAC_WRAPPER] Script failed.")
    traceback.print_exc()
    print("=" * 80)
    raise
finally:
    simulation_app.close()
