"""Build a free-floating PhantomX with the upstream URDF joint frames and visual meshes."""

from math import degrees, radians
from pathlib import Path

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, UsdShade, Vt

# XY origins and reference RPY yaw of j_c1_* in the upstream URDF (+X forward).
HIP_MOUNTS = {
    "rf": (0.1248, -0.06164, 45),
    "rm": (0, -0.1034, 0),
    "rr": (-0.1248, -0.06164, -45),
    "lf": (0.1248, 0.06164, 135),
    "lm": (0, 0.1034, 180),
    "lr": (-0.1248, 0.06164, 225),
}
LEG_LINK_MASS = 0.024357719
IDENTITY = Gf.Quatd(1)
COLOURS = {
    "body": (0.08, 0.34, 0.38),
    "connect": (0.52, 0.55, 0.57),
    "thigh_l": (0.74, 0.36, 0.09),
    "tibia_l": (0.14, 0.19, 0.22),
}


def _rpy(roll, pitch, yaw):
    rotations = (
        Gf.Rotation(Gf.Vec3d.ZAxis(), degrees(yaw)).GetQuat(),
        Gf.Rotation(Gf.Vec3d.YAxis(), degrees(pitch)).GetQuat(),
        Gf.Rotation(Gf.Vec3d.XAxis(), degrees(roll)).GetQuat(),
    )
    return rotations[0] * rotations[1] * rotations[2]


def _pose(shape, pos, orient):
    shape.AddTranslateOp().Set(Gf.Vec3d(*pos))
    shape.AddOrientOp().Set(Gf.Quatf(orient))


def _body(stage, path, pos, orient, mass):
    body = UsdGeom.Xform.Define(stage, path)
    _pose(body, pos, orient)
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(mass)


def _visual(stage, path, buffers, mesh, position=(0., 0., 0.), orientation=IDENTITY):
    shape = UsdGeom.Mesh.Define(stage, path)
    vertices, indices, counts = buffers[mesh]
    shape.CreatePointsAttr(vertices)
    shape.CreateFaceVertexIndicesAttr(indices)
    shape.CreateFaceVertexCountsAttr(counts)
    shape.CreateSubdivisionSchemeAttr("none")
    shape.CreateDisplayColorAttr([Gf.Vec3f(*COLOURS[mesh])])
    shape.CreateDoubleSidedAttr(True)
    _pose(shape, position, orientation)


def _collider(shape, material):
    shape.CreateVisibilityAttr("invisible")
    UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(material, materialPurpose="physics")
    # Keep contact distances proportional to these small features (metres).
    try:
        from pxr import PhysxSchema
    except ImportError:  # Vanilla OpenUSD can still author and inspect the robot.
        return
    collision = PhysxSchema.PhysxCollisionAPI.Apply(shape.GetPrim())
    collision.CreateContactOffsetAttr(0.002)
    collision.CreateRestOffsetAttr(0.0)


def _box(stage, path, center, dimensions, material):
    shape = UsdGeom.Cube.Define(stage, path)
    shape.CreateSizeAttr(1.)
    shape.AddTranslateOp().Set(Gf.Vec3d(*center))
    shape.AddScaleOp().Set(Gf.Vec3f(*dimensions))
    _collider(shape, material)


def _capsule(stage, path, start, end, radius, material):
    start, end = Gf.Vec3d(*start), Gf.Vec3d(*end)
    axis = end - start
    shape = UsdGeom.Capsule.Define(stage, path)
    shape.CreateAxisAttr("Z")
    shape.CreateRadiusAttr(radius)
    shape.CreateHeightAttr(axis.GetLength())
    _pose(shape, (start + end) * 0.5, Gf.Rotation(Gf.Vec3d.ZAxis(), axis.GetNormalized()).GetQuat())
    _collider(shape, material)


def _joint(stage, path, parent, child, offset, rest_orientation):
    j = UsdPhysics.RevoluteJoint.Define(stage, path)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateLocalPos0Attr(Gf.Vec3f(*offset))
    j.CreateLocalRot0Attr(Gf.Quatf(rest_orientation))
    j.CreateLocalPos1Attr(Gf.Vec3f(0))
    j.CreateLocalRot1Attr(Gf.Quatf(1))
    j.CreateAxisAttr("X")
    j.CreateLowerLimitAttr(-150.)
    j.CreateUpperLimitAttr(150.)
    drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateTargetPositionAttr(0.)
    drive.CreateStiffnessAttr(radians(35.))
    drive.CreateDampingAttr(radians(0.65))
    drive.CreateMaxForceAttr(2.8)


def add_hexapod(stage, path="/World/Hexapod", height=0.18):
    """Define the robot on a metre-scale Z-up stage and return its root body path."""
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(0, 0, height))
    base = path + "/base"
    _body(stage, base, (0, 0, 0), Gf.Quatd(1), 0.97559947)
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(base))
    material = UsdShade.Material.Define(stage, path + "/rubber")
    contact = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    contact.CreateStaticFrictionAttr(1.1)
    contact.CreateDynamicFrictionAttr(0.9)
    contact.CreateRestitutionAttr(0.)

    buffers = {}
    with np.load(Path(__file__).with_name("phantomx_meshes.npz"), allow_pickle=False) as meshes:
        for name in COLOURS:
            faces = meshes[name + "_faces"]
            buffers[name] = (
                Vt.Vec3fArray.FromNumpy(meshes[name + "_points"]),
                Vt.IntArray.FromNumpy(faces.reshape(-1)),
                Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32)),
            )
    _visual(stage, base + "/chassis", buffers, "body")
    _box(stage, base + "/collision", (0, 0, 0), (0.267, 0.15, 0.041), material)

    # Merge the two URDF coxa connector bodies across their fixed joint.
    fixed = _rpy(0., 1.5704, 3.14159)
    femur_rest = fixed * _rpy(3.14159, 0., 0.)
    tibia_rest = _rpy(-1.5707, 0., 3.14159)
    for leg, (x, y, yaw) in HIP_MOUNTS.items():
        coxa_offset = Gf.Vec3d(x, y, 0.001116)
        coxa_rest = _rpy(0., 4.7123, radians(yaw))
        thigh_offset = Gf.Vec3d(0., -0.054, 0.)
        knee_offset = Gf.Vec3d(0., -0.0645, -0.0145)
        thigh_position = coxa_offset + coxa_rest.Transform(thigh_offset)
        thigh_orientation = coxa_rest * femur_rest
        tibia_position = thigh_position + thigh_orientation.Transform(knee_offset)

        coxa, femur, tibia = [f"{path}/{part}_{leg}" for part in ("c1", "thigh", "tibia")]
        _body(stage, coxa, coxa_offset, coxa_rest, 2 * LEG_LINK_MASS)
        _body(stage, femur, thigh_position, thigh_orientation, LEG_LINK_MASS)
        _body(stage, tibia, tibia_position, thigh_orientation * tibia_rest, LEG_LINK_MASS)
        _joint(stage, f"{path}/j_c1_{leg}", base, coxa, coxa_offset, coxa_rest)
        _joint(stage, f"{path}/j_thigh_{leg}", coxa, femur, thigh_offset, femur_rest)
        _joint(stage, f"{path}/j_tibia_{leg}", femur, tibia, knee_offset, tibia_rest)

        connector_center = Gf.Vec3d(0., -0.0252, 0.)
        _visual(stage, coxa + "/proximal", buffers, "connect", connector_center)
        _visual(stage, coxa + "/distal", buffers, "connect",
                thigh_offset + fixed.Transform(connector_center), fixed)
        _visual(stage, femur + "/visual", buffers, "thigh_l")
        _visual(stage, tibia + "/visual", buffers, "tibia_l")
        _box(stage, coxa + "/collision", (0, -0.025, 0), (0.041, 0.065, 0.024), material)
        _capsule(stage, femur + "/collision", (0, 0, 0), knee_offset, 0.014, material)
        _capsule(stage, tibia + "/collision", (0, 0, 0), (0.00155, 0.15055, 0.0288), 0.010, material)

    return base
