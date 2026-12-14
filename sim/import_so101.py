"""Convert the official SO-101 URDF (TheRobotStudio/SO-ARM100, so101_new_calib.urdf) to assets/so101/so101.usd.

  run.bat sim\import_so101.py

Import settings: fixed base, position drives on all 6 joints, convex decomposition for the jaws
(a single convex hull would fill the gap between the fingers), inertia from the URDF.
"""
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.kit.commands
from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.asset.importer.urdf")
app.update()
from isaacsim.asset.importer.urdf import _urdf

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(ROOT, "assets", "SO-ARM100", "Simulation", "SO101", "so101_new_calib.urdf")
OUT = os.path.join(ROOT, "assets", "so101", "so101.usd")
os.makedirs(os.path.dirname(OUT), exist_ok=True)

status, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
cfg.merge_fixed_joints = False
cfg.fix_base = True
cfg.make_default_prim = True
cfg.self_collision = False
cfg.import_inertia_tensor = True
cfg.convex_decomp = True
cfg.distance_scale = 1.0
cfg.create_physics_scene = False
cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
cfg.default_drive_strength = 1000.0
cfg.default_position_drive_damping = 50.0

status, path = omni.kit.commands.execute("URDFParseAndImportFile", urdf_path=URDF, import_config=cfg,
                                         dest_path=OUT, get_articulation_root=True)
print("[import] status", status, "articulation root:", path, "->", OUT, flush=True)
app.close()
