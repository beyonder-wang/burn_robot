import asyncio
import omni.usd
import omni.kit.app

SCENE_PATH = "/nvme-ssd/wangboyu/burn_robot_mvp/outputs/burn_robot_scene_with_ur5e.usda"

async def load_scene():
    app = omni.kit.app.get_app()

    # 等待 Isaac Sim 基础服务完全启动
    for _ in range(120):
        await app.next_update_async()

    print("=" * 80)
    print("[LOAD_SCENE] Trying to open scene:")
    print(SCENE_PATH)
    print("=" * 80)

    ctx = omni.usd.get_context()
    result = await ctx.open_stage_async(SCENE_PATH)

    print("=" * 80)
    print("[LOAD_SCENE] open_stage_async result:", result)
    stage = ctx.get_stage()
    print("[LOAD_SCENE] stage object:", stage)
    if stage:
        print("[LOAD_SCENE] default prim:", stage.GetDefaultPrim())
        print("[LOAD_SCENE] Scene should now be loaded.")
    else:
        print("[LOAD_SCENE] ERROR: stage is None.")
    print("=" * 80)

    # 尝试切到场景里的 TopCamera
    try:
        from omni.kit.viewport.utility import get_active_viewport
        viewport = get_active_viewport()
        if viewport:
            viewport.camera_path = "/World/TopCamera"
            print("[LOAD_SCENE] Switched viewport camera to /World/TopCamera")
        else:
            print("[LOAD_SCENE] No active viewport found.")
    except Exception as e:
        print("[LOAD_SCENE] Viewport camera switch skipped:", repr(e))

asyncio.ensure_future(load_scene())
