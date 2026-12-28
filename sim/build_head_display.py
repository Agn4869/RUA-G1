"""Build the G1 display shell and its two convex collision regions in head_link mm.
The decorative lens surface and trim are deliberately non-colliding.
"""

from pathlib import Path
import math
import xml.etree.ElementTree as ET
import numpy as np
from scipy.interpolate import PchipInterpolator

root = ET.Element("display")
# z, back x, front x, half width. Keep the original mounting frame and crown height.
profile = np.array(
    [
        [324, -54, 42, 66],
        [335, -58, 45, 76],
        [342, -54, 39, 72],
        [351, -49, 29, 49],
        [361, -42, 23, 37],
        [372, -33, 22, 31],
        [382, -29, 29, 30],
        [386, -32, 43, 34],
        [394, -41, 54, 41],
        [407, -50, 62, 47],
        [425, -58, 67, 52],
        [444, -63, 70, 55],
        [461, -66, 72, 56],
        [477, -66, 74, 56],
        [489, -65, 73, 55],
        [499, -62, 70, 52],
        [509, -56, 64, 47],
        [518, -47, 54, 41],
        [525, -33, 40, 30],
        [529, -20, 25, 18],
        [530.5, -4, 7, 5],
    ]
)
curve = PchipInterpolator(profile[:, 0], profile[:, 1:], axis=0)


def point(z, t, offset=0):
    rear, front, w = curve(z)
    a = math.cos(t)
    b = math.sin(t)
    # Slight flattening across the sensor window.
    x = (front + rear) / 2 + (front - rear) / 2 * a * (1 + 0.25 * b * b)
    return np.array([x + offset * a, (w + offset) * b, z]) * 0.001


def mesh(name, points, faces=None):
    attrs = dict(
        name=name, vertex=" ".join(f"{v:.7f}" for v in np.array(points).ravel())
    )
    if faces is not None:
        attrs.update(face=" ".join(map(str, np.array(faces).ravel())), inertia="shell")
    ET.SubElement(root, "mesh", **attrs)


def visual(name, mesh, rgba):
    ET.SubElement(root, "geom", name=name, type="mesh", mesh=mesh, rgba=rgba)


N = 64
levels = sorted(set(profile[:, 0]) | set(range(326, 530, 3)))
verts = [point(z, 2 * math.pi * j / N) for z in levels for j in range(N)]
faces = []
for i, z in enumerate(levels):
    for j in range(N):
        k = i * N + j
        l = i * N + (j + 1) % N
        if i:
            faces.extend([(k - N, l - N, k), (k, l - N, l)])
        if 0 < j < N - 1:
            if i == 0:
                faces.append((0, l, k))
            if i == len(levels) - 1:
                faces.append((i * N, k, l))
mesh("g1_head_surface", verts, faces)
visual("head_link", "g1_head_surface", ".145 .151 .162 1")
for name, lo, hi in [("neck", 324, 382), ("cranium", 382, 531)]:
    mesh("g1_" + name, [p for p in verts if lo - 1e-5 <= p[2] * 1000 <= hi + 1e-5])
    ET.SubElement(
        root, "collision", type="mesh", name="g1_" + name + "_shell", mesh="g1_" + name
    )


# Curved lens patch follows the same crown and cheek contours.
def patch(name, low, high, width, offset, color):
    points = []
    triangles = []
    cols, rows = 40, 32
    for i in range(rows + 1):
        y = 2 * i / rows - 1
        z = low + (high - low) * i / rows
        span = width * (max(0.001, 1 - y**6)) ** (1 / 6)
        for j in range(cols + 1):
            points.append(point(z, (2 * j / cols - 1) * span, offset))
            k = len(points) - 1
            if j and i:
                triangles.extend(
                    [(k - cols - 2, k - cols - 1, k - 1), (k - 1, k - cols - 1, k)]
                )
    mesh(name, points, triangles)
    visual(name, name, color)


patch("visor", 396, 482, 1.22, 0.52, ".029 .041 .060 1")
patch("camera_bar", 441, 451, 0.58, 1.1, ".01 .012 .018 1")
for i, t in enumerate([-0.425, 0.425]):
    ET.SubElement(
        root,
        "geom",
        type="ellipsoid",
        name="optic_" + str(i),
        size=".0016 .0032 .0032",
        pos=" ".join(map(str, point(446, t, 1.25))),
        rgba=".095 .20 .26 1",
    )
ET.ElementTree(root).write(
    Path(__file__).resolve().parents[1] / "assets/g1/head_visual.xml", encoding="utf-8"
)
