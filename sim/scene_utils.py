"""Small pxr helpers shared by the scene builders (materials, boxes, transforms)."""
import math

from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade


def quat_yaw(yaw):
    """Gf.Quatf for a rotation about +Z (radians)."""
    return Gf.Quatf(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def set_pose(xformable, pos=(0, 0, 0), quat=None, scale=None):
    x = UsdGeom.Xformable(xformable)
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    x.AddOrientOp().Set(quat if quat is not None else Gf.Quatf(1, 0, 0, 0))
    if scale is not None:
        x.AddScaleOp().Set(Gf.Vec3f(*scale))


def make_material(stage, path, color, emissive=None, roughness=0.6):
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(emissive or (0, 0, 0))))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def box(stage, path, size, pos, quat=None, mat=None, collision=True):
    """Axis-aligned box of full size (sx, sy, sz) centred at pos (local to parent)."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    set_pose(cube, pos, quat, size)
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    if mat is not None:
        bind(cube.GetPrim(), mat)
    return cube


def physics_material(stage, path, static_f, dynamic_f, restitution=0.0, combine=None):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(restitution)
    if combine:
        PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr(combine)
    return mat


def bind_physics(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")
