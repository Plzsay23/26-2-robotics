"""Fixed layout of the loading zone (single source of truth for the simulator and the arm controller).

World frame: metres, z up. The guide line's last straight runs along +Y at x = 1.45 (see sim/track.py).

Docking tolerance (derived from the cargo bin, see docs): the waypoint place pose is fixed, so the
Duckiebot must stop with the bin centre within
  along-track  +-DOCK_TOL_ALONG, across-track +-DOCK_TOL_ACROSS, heading +-DOCK_TOL_YAW_DEG
of the nominal pose below, otherwise the cube lands on a bin wall.
"""
import math

# nominal Duckiebot stop pose (axle centre) at the stop line
DOCK_X, DOCK_Y, DOCK_YAW_DEG = 1.45, 1.092, 90.0   # measured: trials A-01..A-03 stop at y 1.091-1.093
BIN_OFFSET = -0.035            # bin centre is 3.5 cm behind the axle (duckiebot.BIN_LOCAL)
BIN_INNER = (0.075, 0.06)      # along, across [m]
BIN_FLOOR_Z = 0.0318 + 0.047   # world z of the bin floor top when parked
CUBE_SIZE = 0.025
DOCK_TOL_ALONG = (BIN_INNER[0] - CUBE_SIZE) / 2 - 0.005    # 0.020 m
DOCK_TOL_ACROSS = (BIN_INNER[1] - CUBE_SIZE) / 2 - 0.005   # 0.0125 m
DOCK_TOL_YAW_DEG = 10.0

# platform (table) carrying the SO-101 and the cube
PLATFORM_CENTER = (1.78, 1.05)
PLATFORM_SIZE = (0.40, 0.60, 0.05)
PLATFORM_TOP = PLATFORM_SIZE[2]

# SO-101 base on the platform, yawed 180 deg so its zero pose points at the track (-X)
ARM_BASE_XY = (1.66, 1.057)   # in line with the nominal bin centre
ARM_BASE_YAW_DEG = 180.0

# cube: fixed position on the platform (world)
CUBE_XY = (1.66, 0.85)
CUBE_Z = PLATFORM_TOP + CUBE_SIZE / 2


def world_to_arm(x, y, z):
    """World point -> SO-101 base_link frame."""
    c, s = math.cos(math.radians(ARM_BASE_YAW_DEG)), math.sin(math.radians(ARM_BASE_YAW_DEG))
    dx, dy = x - ARM_BASE_XY[0], y - ARM_BASE_XY[1]
    return (c * dx + s * dy, -s * dx + c * dy, z - PLATFORM_TOP)


def nominal_bin_center():
    yaw = math.radians(DOCK_YAW_DEG)
    return (DOCK_X + BIN_OFFSET * math.cos(yaw), DOCK_Y + BIN_OFFSET * math.sin(yaw))
