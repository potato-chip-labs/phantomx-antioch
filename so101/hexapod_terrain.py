"""A single static beveled sill and a whole-robot crossing check."""

from itertools import product

import numpy as np

# Floor footprint x=[0.32, 0.38] and y=[-0.65, 0.65], in metres.
SILL_NEAR = 0.32
SILL_FAR = 0.38
SILL_HALF_WIDTH = 0.65


def add_sill(stage, height):
    from pxr import Gf, UsdGeom, UsdPhysics

    bevel = 0.012
    profile = [
        (SILL_NEAR, 0),
        (SILL_FAR, 0),
        (SILL_FAR - bevel, height),
        (SILL_NEAR + bevel, height),
    ]
    sill = UsdGeom.Mesh.Define(stage, "/World/Track/Sill")
    sill.CreatePointsAttr(
        [Gf.Vec3f(x, y, z) for y in (-SILL_HALF_WIDTH, SILL_HALF_WIDTH) for x, z in profile]
    )
    faces = [(0, 1, 2, 3), (7, 6, 5, 4), (0, 4, 5, 1), (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0)]
    sill.CreateFaceVertexCountsAttr([4] * len(faces))
    sill.CreateFaceVertexIndicesAttr([index for face in faces for index in face])
    sill.CreateSubdivisionSchemeAttr("none")
    sill.CreateDisplayColorAttr([Gf.Vec3f(0.83, 0.38, 0.08)])
    UsdPhysics.CollisionAPI.Apply(sill.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(sill.GetPrim()).CreateApproximationAttr("convexHull")
    try:
        from pxr import PhysxSchema
    except ImportError:
        return
    collision = PhysxSchema.PhysxCollisionAPI.Apply(sill.GetPrim())
    collision.CreateContactOffsetAttr(0.002)
    collision.CreateRestOffsetAttr(0.0)


def collision_bound_corners(stage, link_names, root="/World/Hexapod"):
    """Get conservative local-frame bounds of the collision primitive on every rigid link."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    corners = []
    for link in link_names:
        collider = stage.GetPrimAtPath(f"{root}/{link}/collision")
        if not collider.HasAPI(UsdPhysics.CollisionAPI):
            raise ValueError(f"missing collider for {link}")
        extent = UsdGeom.Boundable.ComputeExtentFromPlugins(
            UsdGeom.Boundable(collider), Usd.TimeCode.Default()
        )
        transform = UsdGeom.Xformable(collider).GetLocalTransformation()
        corners.append(
            [transform.Transform(Gf.Vec3d(*corner)) for corner in product(*zip(*extent, strict=True))]
        )
    return np.asarray(corners)


def sill_metrics(poses, corners, height):
    # Every measured link pose transforms its own conservative, oriented collision bounds.
    quat = poses[:, :, None, 3:6]
    scalar = poses[:, :, None, 6:7]
    rotated = corners + 2 * np.cross(quat, np.cross(quat, corners) + scalar * corners)
    world = rotated + poses[:, :, None, :3]
    initial_gap = SILL_NEAR - float(world[0, ..., 0].max())
    final_gap = float(world[-1, ..., 0].min()) - SILL_FAR
    side_margin = SILL_HALF_WIDTH - float(np.abs(world[..., 1]).max())
    results = {
        "sill_height_m": height,
        "sill_near_x_m": SILL_NEAR,
        "sill_far_x_m": SILL_FAR,
        "initial_gap_to_sill_m": initial_gap,
        "final_clearance_past_sill_m": final_gap,
        "minimum_sill_side_margin_m": side_margin,
    }
    checks = {
        "entire robot starts before sill": initial_gap > 0,
        "entire robot clears far edge of sill": final_gap > 0,
        "crosses between sill endpoints": side_margin > 0,
    }
    return results, checks
