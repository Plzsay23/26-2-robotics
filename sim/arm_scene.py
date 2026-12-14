"""Loading zone: platform + SO-101 (referenced from assets/so101/so101.usd) + red cube (fixed start pose)."""
import math
import os

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from robotics_final import layout as L
from scene_utils import bind_physics, physics_material, quat_yaw, set_pose

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SO101_USD = os.path.join(ROOT, "assets", "so101", "so101.usd")


def build(stage, world):
    from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
    from isaacsim.core.utils.stage import add_reference_to_stage

    FixedCuboid("/World/Platform", name="platform",
                position=np.array([L.PLATFORM_CENTER[0], L.PLATFORM_CENTER[1], L.PLATFORM_TOP / 2]),
                scale=np.array(L.PLATFORM_SIZE), color=np.array([0.55, 0.42, 0.30]))

    add_reference_to_stage(usd_path=SO101_USD, prim_path="/World/SO101")
    arm_prim = stage.GetPrimAtPath("/World/SO101")
    set_pose(arm_prim, (L.ARM_BASE_XY[0], L.ARM_BASE_XY[1], L.PLATFORM_TOP), quat_yaw(math.radians(L.ARM_BASE_YAW_DEG)))

    cube = DynamicCuboid("/World/Cube", name="cube",
                         position=np.array([L.CUBE_XY[0], L.CUBE_XY[1], L.CUBE_Z]),
                         scale=np.array([L.CUBE_SIZE] * 3), color=np.array([0.9, 0.05, 0.05]), mass=0.02)

    # grippy contact: cube and both jaws
    grip = physics_material(stage, "/World/Looks/grip_phys", 1.5, 1.2, combine="max")
    bind_physics(stage.GetPrimAtPath("/World/Cube"), grip)
    for p in Usd.PrimRange(arm_prim):
        if "jaw" in p.GetName().lower() or p.GetName() in ("gripper_link",):
            bind_physics(p, grip)

    root = None
    for p in Usd.PrimRange(arm_prim):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            root = str(p.GetPath())
            break
    return {"arm_root": root or "/World/SO101", "cube": "/World/Cube"}
