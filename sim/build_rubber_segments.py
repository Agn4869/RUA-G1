"""Offline STL partition. Split wrist-axis slices by palm height and connectivity
before convexification so the thumb does not bridge the hollow of the palm."""

import numpy as np
import virtual
from pathlib import Path

SIDES = ("left", "right")


def read(side):
    f = virtual.XML.parent / "meshes/articulated" / (side + "_rubber_hand.STL")
    return np.fromfile(
        f, dtype=[("n", "3f"), ("v", "(3,3)f"), ("attr", "u2")], offset=84
    )["v"].astype(float)


from scipy.spatial import ConvexHull
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

for s in SIDES:
    f = read(s)
    u, inv = np.unique(f.reshape(-1, 3), axis=0, return_inverse=True)
    indices = inv.reshape(-1, 3)
    parts = {}
    centers = f.mean(axis=1)
    for low, high in zip(
        [-0.04, 0.022, 0.04, 0.058, 0.068, 0.08, 0.095, 0.105, 0.114, 0.122],
        [0.022, 0.04, 0.058, 0.068, 0.08, 0.095, 0.105, 0.114, 0.122, 0.16],
    ):
        edges = (
            [-0.1, -0.012, 0.011, 0.034, 0.1] if 0.022 <= low < 0.08 else [-0.1, 0.1]
        )
        for bottom, top in zip(edges, edges[1:]):
            tri = indices[
                (centers[:, 0] >= low)
                & (centers[:, 0] < high)
                & (centers[:, 2] >= bottom)
                & (centers[:, 2] < top)
            ]
            v, tr = np.unique(tri, return_inverse=True)
            tr = tr.reshape(-1, 3)
            mat = coo_matrix(
                (np.ones(tr.size), (tr.ravel(), np.roll(tr, 1, axis=1).ravel())),
                shape=(len(v), len(v)),
            )
            n, lab = connected_components(mat, directed=False)
            for k in range(n):
                p = u[v[lab == k]]
                if len(p) < 5 or np.linalg.matrix_rank(p - p[0]) != 3:
                    continue
                hull = ConvexHull(p)
                if hull.volume < 1e-10:
                    continue
                parts["part%d" % len(parts)] = p[hull.vertices].astype("f")
    print(s, len(parts))
    np.savez_compressed(Path(__file__).resolve().parents[1] / "assets/g1" / (s + "_segments.npz"), **parts)
