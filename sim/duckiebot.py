"""Duckiebot built from primitives: chassis + 2 driven wheels + caster + cargo bin + LED + front camera.

Dimensions follow the real DB21 where it matters for kinematics:
  wheel radius r = 0.0318 m, wheel separation (baseline) L = 0.10 m.
"""
import math

from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from scene_utils import bind, bind_physics, box, make_material, physics_material, quat_yaw, set_pose

WHEEL_RADIUS = 0.0318
WHEEL_WIDTH = 0.02
WHEEL_BASE = 0.10            # distance between wheel centres (L)
CHASSIS_MASS = 0.8
WHEEL_MASS = 0.03
CAM_LOCAL = (0.07, 0.0, 0.075)   # relative to chassis frame (axle centre)
CAM_PITCH_DEG = 40.0             # tilted down so the floor line is visible
CAM_FOCAL = 10.0                 # with 20.955 aperture -> ~92 deg horizontal FOV
BIN_LOCAL = (-0.035, 0.0)        # bin centre (x, y) relative to axle centre
BIN_INNER = (0.075, 0.06)        # inner x, y size
BIN_FLOOR_Z = 0.047              # local z of bin floor top
BIN_WALL_H = 0.03


def build(stage, path="/World/Duckiebot", pos=(0.0, 0.0), yaw=0.0):
    root = UsdGeom.Xform.Define(stage, path)
    set_pose(root, (pos[0], pos[1], 0.0), quat_yaw(yaw))

    mat_body = make_material(stage, path + "/Looks/body", (0.95, 0.75, 0.05))
    mat_dark = make_material(stage, path + "/Looks/dark", (0.08, 0.08, 0.08))
    mat_bin = make_material(stage, path + "/Looks/bin", (0.2, 0.35, 0.8))
    mat_led = make_material(stage, path + "/Looks/led", (0.1, 0.1, 0.1))
    pm_wheel = physics_material(stage, path + "/Looks/wheel_phys", 1.2, 1.0, combine="max")
    pm_caster = physics_material(stage, path + "/Looks/caster_phys", 0.0, 0.0, combine="min")

    # ---- chassis (articulation root body)
    ch = UsdGeom.Xform.Define(stage, path + "/chassis")
    set_pose(ch, (0, 0, WHEEL_RADIUS))
    UsdPhysics.RigidBodyAPI.Apply(ch.GetPrim())
    UsdPhysics.MassAPI.Apply(ch.GetPrim()).CreateMassAttr(CHASSIS_MASS)
    UsdPhysics.ArticulationRootAPI.Apply(ch.GetPrim())
    art = PhysxSchema.PhysxArticulationAPI.Apply(ch.GetPrim())
    art.CreateEnabledSelfCollisionsAttr(False)
    art.CreateSolverPositionIterationCountAttr(16)
    art.CreateSolverVelocityIterationCountAttr(4)

    box(stage, path + "/chassis/body", (0.17, 0.07, 0.045), (-0.02, 0, 0.0225 - 0.005), mat=mat_body)
    # caster ball under the rear
    cs = UsdGeom.Sphere.Define(stage, path + "/chassis/caster")
    cs.CreateRadiusAttr(0.0155)
    set_pose(cs, (-0.085, 0, 0.0155 - WHEEL_RADIUS))
    UsdPhysics.CollisionAPI.Apply(cs.GetPrim())
    bind(cs.GetPrim(), mat_dark)
    bind_physics(cs.GetPrim(), pm_caster)

    # cargo bin on top (open box)
    bx, by = BIN_LOCAL
    ix, iy = BIN_INNER
    t = 0.004
    z0 = BIN_FLOOR_Z
    box(stage, path + "/chassis/bin_floor", (ix + 2 * t, iy + 2 * t, t), (bx, by, z0 - t / 2), mat=mat_bin)
    box(stage, path + "/chassis/bin_front", (t, iy + 2 * t, BIN_WALL_H), (bx + ix / 2 + t / 2, by, z0 + BIN_WALL_H / 2), mat=mat_bin)
    box(stage, path + "/chassis/bin_back", (t, iy + 2 * t, BIN_WALL_H), (bx - ix / 2 - t / 2, by, z0 + BIN_WALL_H / 2), mat=mat_bin)
    box(stage, path + "/chassis/bin_left", (ix, t, BIN_WALL_H), (bx, by + iy / 2 + t / 2, z0 + BIN_WALL_H / 2), mat=mat_bin)
    box(stage, path + "/chassis/bin_right", (ix, t, BIN_WALL_H), (bx, by - iy / 2 - t / 2, z0 + BIN_WALL_H / 2), mat=mat_bin)

    # camera mast + LED (visual only)
    box(stage, path + "/chassis/mast", (0.015, 0.03, 0.05), (0.06, 0, 0.045), mat=mat_dark, collision=False)
    led = UsdGeom.Sphere.Define(stage, path + "/chassis/led")
    led.CreateRadiusAttr(0.012)
    set_pose(led, (0.03, 0, 0.085))
    bind(led.GetPrim(), mat_led)

    # ---- wheels
    for side, sy in (("left", +1), ("right", -1)):
        wp = f"{path}/{side}_wheel"
        w = UsdGeom.Xform.Define(stage, wp)
        set_pose(w, (0, sy * WHEEL_BASE / 2, WHEEL_RADIUS))
        UsdPhysics.RigidBodyAPI.Apply(w.GetPrim())
        UsdPhysics.MassAPI.Apply(w.GetPrim()).CreateMassAttr(WHEEL_MASS)
        cyl = UsdGeom.Cylinder.Define(stage, wp + "/geom")
        cyl.CreateRadiusAttr(WHEEL_RADIUS)
        cyl.CreateHeightAttr(WHEEL_WIDTH)
        cyl.CreateAxisAttr("Y")
        bind(cyl.GetPrim(), mat_dark)
        # collision: a sphere of the wheel radius (a PhysX cylinder chatters on flat ground)
        col = UsdGeom.Sphere.Define(stage, wp + "/collision")
        col.CreateRadiusAttr(WHEEL_RADIUS)
        col.CreatePurposeAttr("guide")
        UsdPhysics.CollisionAPI.Apply(col.GetPrim())
        bind_physics(col.GetPrim(), pm_wheel)

        j = UsdPhysics.RevoluteJoint.Define(stage, f"{path}/chassis/{side}_wheel_joint")
        j.CreateBody0Rel().SetTargets([ch.GetPath()])
        j.CreateBody1Rel().SetTargets([w.GetPath()])
        j.CreateAxisAttr("Y")
        j.CreateLocalPos0Attr(Gf.Vec3f(0, sy * WHEEL_BASE / 2, 0))
        j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(0.0)
        d.CreateDampingAttr(50.0)      # velocity drive (USD angular units: per degree)
        d.CreateMaxForceAttr(2.0)
        d.CreateTargetVelocityAttr(0.0)

    return {
        "root": path,
        "chassis": path + "/chassis",
        "camera": path + "/chassis/camera",
        "led_material": path + "/Looks/led/Shader",
        "wheel_joints": ["left_wheel_joint", "right_wheel_joint"],
    }


def camera_quat_world_convention():
    """Camera orientation (Isaac 'world' camera axes: +X forward, +Z up) pitched down."""
    th = math.radians(CAM_PITCH_DEG)
    return (math.cos(th / 2), 0.0, math.sin(th / 2), 0.0)
