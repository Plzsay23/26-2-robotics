"""Floor, black guide line (straight + left curve + straight) and red stop line at the loading dock.

All lines are visual only (no collision) so the wheels never catch on them.
Coordinates in metres, world frame (z up).
"""
import math

LINE_W = 0.03          # black line width
STOP_W = 0.04          # red stop line width (along travel direction)
STOP_LEN = 0.20        # red stop line length (across the line)

# path: start (0,0) heading +X, straight 1.0 m, left arc R=0.45 (90 deg), straight 0.9 m (+Y)
STRAIGHT1 = 1.0
ARC_R = 0.45
STRAIGHT2 = 0.9
STOP_S = 0.75          # arc-length along the last straight where the stop line is centred


def centerline(ds=0.01):
    """List of (x, y, heading) samples along the guide line."""
    pts = []
    n1 = int(STRAIGHT1 / ds)
    for i in range(n1 + 1):
        pts.append((i * ds, 0.0, 0.0))
    cx, cy = STRAIGHT1, ARC_R
    na = int((math.pi / 2) * ARC_R / ds)
    for i in range(1, na + 1):
        a = -math.pi / 2 + (math.pi / 2) * i / na
        pts.append((cx + ARC_R * math.cos(a), cy + ARC_R * math.sin(a), a + math.pi / 2))
    x0, y0 = STRAIGHT1 + ARC_R, ARC_R
    n2 = int(STRAIGHT2 / ds)
    for i in range(1, n2 + 1):
        pts.append((x0, y0 + i * ds, math.pi / 2))
    return pts


def stop_line_pose():
    """Centre (x, y) of the red stop line and the travel heading there."""
    return (STRAIGHT1 + ARC_R, ARC_R + STOP_S), math.pi / 2


def lateral_error(x, y):
    """Signed-free distance from (x, y) to the nearest centerline sample (ground-truth evaluation only)."""
    return min(math.hypot(x - px, y - py) for px, py, _ in centerline(0.005))


def build(stage, root="/World/Track"):
    from pxr import Gf, UsdGeom, UsdLux

    from scene_utils import box, make_material, quat_yaw

    UsdGeom.Xform.Define(stage, root)
    black = make_material(stage, root + "/Looks/black", (0.02, 0.02, 0.02), roughness=0.9)
    red = make_material(stage, root + "/Looks/red", (0.85, 0.05, 0.05), roughness=0.9)

    pts = centerline(0.02)
    for i in range(len(pts) - 1):
        x0, y0, _ = pts[i]
        x1, y1, _ = pts[i + 1]
        seg = math.hypot(x1 - x0, y1 - y0)
        yaw = math.atan2(y1 - y0, x1 - x0)
        box(stage, f"{root}/line_{i:04d}", (seg + 0.004, LINE_W, 0.001),
            ((x0 + x1) / 2, (y0 + y1) / 2, 0.0006), quat_yaw(yaw), mat=black, collision=False)

    (sx, sy), heading = stop_line_pose()
    box(stage, root + "/stop_line", (STOP_W, STOP_LEN, 0.0012), (sx, sy, 0.0008),
        quat_yaw(heading), mat=red, collision=False)

    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
    sun.CreateIntensityAttr(1500.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35, 20, 0))
