"""Bake world vertices in metres. Keep the source XY origin, remove the surveyed floor tilt."""

import sys

import numpy as np
from pxr import Usd, UsdGeom

stage = Usd.Stage.Open(sys.argv[1])
assert (
    UsdGeom.GetStageMetersPerUnit(stage) == 1 and UsdGeom.GetStageUpAxis(stage) == "Z"
)
cache = UsdGeom.XformCache()
a = np.deg2rad(1.5)
rot = np.array([[1, 0, 0], [0, np.cos(a), np.sin(a)], [0, -np.sin(a), np.cos(a)]])
for group in ["Collisions", "Visual"]:
    points, faces = [], []
    offset = 0
    for i, p in enumerate(stage.GetDefaultPrim().GetChild(group).GetChildren()):
        m = UsdGeom.Mesh(p)
        transform = np.array(cache.GetLocalToWorldTransform(p))
        xyz = np.asarray(m.GetPointsAttr().Get()) @ transform[:3, :3] + transform[3, :3]
        xyz = (xyz @ rot).astype("f")
        if group == "Collisions":
            print(i, *np.round(xyz.min(0), 4), *np.round(xyz.max(0), 4), p.GetName())
        assert np.all(np.asarray(m.GetFaceVertexCountsAttr().Get()) == 3)
        faces.append(np.asarray(m.GetFaceVertexIndicesAttr().Get()) + offset)
        points.append(xyz)
        offset += len(xyz)
    np.savez_compressed(
        group + ".npz", xyz=np.concatenate(points), indices=np.concatenate(faces)
    )
