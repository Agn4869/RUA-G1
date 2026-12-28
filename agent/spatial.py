"""Read-only tabletop geometry. Nominal torso_link <- d435_link, not a motion target."""
import cv2
import numpy as np
from scipy.optimize import least_squares

# assets/walk/g1_29dof_rev_1_0.urdf
C, S = np.cos(.8307767239493), np.sin(.8307767239493)
R = np.array([[C, 0, S], [0, 1, 0], [-S, 0, C]])
ORIGIN = np.array([.0576235, .01753, .42987])


def plane(q):
    rng = np.random.default_rng(1)
    sample = q[rng.integers(len(q), size=2500)]
    a, b, c = sample[rng.integers(len(sample), size=(3, 160))]
    normals = np.cross(a-b, a-c)
    normals /= np.linalg.norm(normals, axis=1)[:, None] + 1e-12
    offsets = (normals*a).sum(1)
    votes = (abs(np.einsum("ij,kj->ik", sample, normals)-offsets) < .009).sum(0)
    votes[abs(normals[:, 2]) < .9] = 0
    i = votes.argmax()
    n, h = normals[i], offsets[i]
    for _ in range(3):
        x = q[abs(np.einsum("ij,j->i", q, n)-h) < .008]
        if len(x) < len(q)*.25:
            raise ValueError("桌面点不足")
        n = np.linalg.eigh(np.cov(x.T))[1][:, 0]
        n *= np.sign(n[2])
        h = x.mean(0) @ n
    if n[2] < .9 or min(np.ptp(x[:, :2], axis=0)) < .25:
        raise ValueError("未找到平整桌面")
    return n, h


def candidate(xy, z):
    span = np.ptp(np.percentile(xy, [3, 97], axis=0), axis=0)
    top = np.percentile(z, 97)
    if .099 < top < .137 and min(span) > .028 and max(span) < .105:
        side = xy[(z > .05) & (z < .095)]
        if len(side) < 80:
            return
        # Fit only the visible arc of a nominal 66 mm can.
        def residual(center):
            return np.linalg.norm(side-center, axis=1)-.033
        lid = xy[z > top-.012]
        if len(lid) < 60:
            return
        def fit(center):
            # Lid samples lie inside the disk. Do not fit the incomplete lid as an arc.
            outside = np.maximum(np.linalg.norm(lid-center, axis=1)-.033, 0)
            return np.r_[residual(center), outside*2]
        center = least_squares(fit, np.median(lid, axis=0)+[.008, 0],
                               loss="soft_l1", f_scale=.003).x
        arc = side[abs(residual(center)) < .008]
        if (len(arc) >= .55*len(side) and (np.linalg.norm(np.ptp(arc, axis=0)) > .04
                or min(np.ptp(np.percentile(lid, [5,95], axis=0), axis=0)) > .026)
                and np.percentile(np.linalg.norm(lid-center, axis=1), 90) < .038):
            return "can", center, .058
    if .21 < top < .36 and min(span) > .17 and max(span) < .40:
        rim = xy[(z > .133) & (z < .16)]
        if len(rim) < 300:
            return
        center, axes, angle = cv2.fitEllipse(rim.astype("f"))
        if .19 < min(axes) and max(axes) < .39:
            t = np.deg2rad(angle)
            norm = (rim-center) @ [[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]] * 2/axes
            bins = np.arctan2(norm[:, 1], norm[:, 0])
            if (np.histogram(bins, 12, (-np.pi, np.pi))[0] > 5).sum() >= 9 and np.median(abs(np.linalg.norm(norm,axis=1)-1)) < .12:
                return "basket", center, float(np.percentile(z[z < .175], 97))


def locate(depth, K):
    d, k = np.asarray(depth), np.asarray(K, dtype=float)
    if d.ndim != 2 or k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0,0], k[1,1]) <= 0:
        raise ValueError("缺少有效深度内参")
    v, u = np.nonzero((d > .15) & (d < 1.2))
    if len(u) < max(3000, d.size*.20):
        raise ValueError("近处有效深度不足")
    distance = d[v, u]
    rays = np.column_stack((distance, (k[0,2]-u)*distance/k[0,0], (k[1,2]-v)*distance/k[1,1]))
    q = rays @ R.T + ORIGIN
    n, h = plane(q)
    z = np.einsum("ij,j->i", q, n)-h
    mask = np.zeros(d.shape, np.uint8)
    keep = (z > .035) & (z < .365)
    mask[v, u] = keep
    closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7,7), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(closed)
    ids = labels[v[keep], u[keep]]
    objects = {"can": [], "basket": []}
    points, heights = q[keep], z[keep]
    for i in np.flatnonzero(stats[:, 4] >= 350):
        if not i:
            continue
        sel = ids == i
        if sel.sum() < 250:
            continue
        match = candidate((points[sel]-heights[sel,None]*n)[:, :2], heights[sel])
        if match is None:
            continue
        name, xy, height = match
        point = np.r_[xy, (h-n[:2]@xy)/n[2]] + height*n
        front, left, up = (point-ORIGIN) @ R
        camera = np.array([-left, -up, front])
        pixel = (k @ camera)[:2]/front
        objects[name].append(dict(torso_m=point.tolist(), optical_m=camera.tolist(),
                                  pixel=pixel.round().astype(int).tolist(), height_m=height))
    front_edge = float(np.percentile(q[abs(z)<.008,0], 1))
    return dict(plane=[*n, h], table_front_m=front_edge, targets={k:v[0] for k,v in objects.items() if len(v)==1})


def describe(result):
    items = result["targets"]
    if not items:
        return "未找到唯一的罐体或篮口候选"
    lines = ["深度估计 · 躯干前 / 左 / 上 (cm) · 未标定"]
    for key, label in (("can", "罐心"), ("basket", "篮口")):
        if key in items:
            xyz = np.array(items[key]["torso_m"])*100
            lines.append(label + "  " + " / ".join(f"{x:+.1f}" for x in xyz))
        else:
            lines.append(label + "  未确认")
    if len(items) == 2:
        delta = np.subtract(items["basket"]["torso_m"], items["can"]["torso_m"])
        lines.append(f"水平间距 {np.linalg.norm(delta[:2])*100:.1f} cm")
    return "\n".join(lines)
