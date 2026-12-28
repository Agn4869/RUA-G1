"""Back-project aligned head RGB-D pixels into the pelvis frame."""
import cv2
import numpy as np


def locate(rgb, depth, origin, focal, rotation, *, rim_center=False):
    h, w = depth.shape
    valid = np.isfinite(depth) & (depth > .08) & (depth < 1.8)
    if not valid.any():
        return None, None
    # MuJoCo camera axes are right, up, backward. Pixel centers are half-integers.
    right = (np.arange(w, dtype=np.float32) + .5 - w/2) / focal
    up = (h/2 - .5 - np.arange(h, dtype=np.float32)) / focal
    z = origin[2] + depth*(rotation[2,0]*right + rotation[2,1]*up[:,None] - rotation[2,2])
    def cloud(y, x):
        rays = np.column_stack((right[x], up[y], -np.ones(len(x))))
        return origin + (rays * depth[y,x,None]) @ rotation.T

    r, g, b = cv2.split(rgb)
    red = valid & (r > 65) & (r > 1.6*g) & (r > 1.5*b)
    # Silver lid bordered by the red label. The normal also reveals slight can tilt.
    silver = valid & (b > 75) & (cv2.absdiff(r,b) < 27) & (cv2.absdiff(g,b) < 26)
    # Cut depth edges where a wrist touches the lid in image space.
    jump = cv2.morphologyEx(depth, cv2.MORPH_GRADIENT, np.ones((3,3),np.uint8))
    silver &= jump < .015
    near_red = cv2.dilate(red.astype(np.uint8), np.ones((13,13),np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(silver.astype(np.uint8))
    cans = []
    for k in range(1, n):
        x0,y0,width,height,area = stats[k]
        if area < 180 or area > 6500 or width < 17 or height < 9:
            continue
        roi = np.s_[y0:y0+height,x0:x0+width]
        mask = labels[roi]==k
        if np.count_nonzero(near_red[roi][mask]) < 18:
            continue
        y,x = np.nonzero(mask)
        xyz = cloud(y+y0,x+x0)
        xyz = xyz[abs(xyz[:,2]-np.median(xyz[:,2])) < .008]
        if len(xyz)<150:
            continue
        # Fit a plane to the lid, discarding the tab and edge depth discontinuities.
        for _ in range(2):
            center = xyz.mean(axis=0)
            normal = np.linalg.eigh(np.cov(xyz.T))[1][:,0]
            xyz = xyz[abs((xyz-center)@normal)<.0012]
            if len(xyz)<100:
                break
        if len(xyz)<100 or abs(normal[2]) < .94:
            continue
        normal *= np.sign(normal[2])
        (cx,cy),radius = cv2.minEnclosingCircle(xyz[:,:2].astype(np.float32))
        if not .021 < radius < .029 or np.min(np.ptp(xyz[:,:2],axis=0)) < .037:
            continue
        center = np.array([cx,cy,center[2]])
        cans.append(center - normal*.05765)

    basket = None
    heights = z[valid]
    bins, edges = np.histogram(heights, bins=300, range=(-.1,.5))
    i = bins.argmax()
    if bins[i] > .035*w*h:
        table = np.median(heights[np.abs(heights-edges[i]) < .003])
        rim = valid & (np.abs(z-table-.131)<.003) & (r > 1.1*b) & (g > 60)
        y,x = np.nonzero(rim)
        if len(x)>170:
            points = cloud(y,x)[:,:2].astype(np.float32).copy()
            (cx,cy), axes, _ = cv2.fitEllipse(points)
            minor,major = sorted(axes)
            if .187 < minor < .228 and .28 < major < .33:
                basket = np.array([cx,cy,np.median(z[rim]) if rim_center else table])
    return cans[0] if len(cans)==1 else None, basket
