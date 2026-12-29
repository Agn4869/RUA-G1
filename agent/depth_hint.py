"""Local planar hypothesis for an unmeasured patch. Never modify sensor data."""
import numpy as np


def depth_hint(depth,box,pad=48):
    """Fit inverse optical depth on a ring, excluding the entire requested box."""
    x0,y0,x1,y1=box
    h,w=depth.shape
    if not (0<=x0<x1<=w and 0<=y0<y1<=h):
        raise ValueError("invalid depth ROI")
    roi=depth[y0:y1,x0:x1]
    result=dict(depth_roi_xyxy=list(box),usage="observation_only",status="unknown",
                measured_fraction=round(float(((roi>=.2)&(roi<=7.5)).mean()),4))
    y,x=np.mgrid[max(y0-pad,0):min(y1+pad,h),max(x0-pad,0):min(x1+pad,w)]
    z=depth[y,x]
    valid=((x<x0)|(x>=x1)|(y<y0)|(y>=y1))&(z>=.2)&(z<=7.5)
    if valid.sum()<200:
        return result
    x,y,z=x[valid],y[valid],z[valid]
    design=np.column_stack((x-(x0+x1-1)/2,y-(y0+y1-1)/2,np.ones(len(z))))
    indices=np.random.default_rng(0).integers(len(z),size=(96,3))
    samples=design[indices]
    ok=np.abs(np.linalg.det(samples))>50
    if not ok.any():
        return result
    params=np.linalg.solve(samples[ok],(1/z[indices[ok]])[...,None])[...,0]
    def match(m):
        return np.abs(1/np.maximum(.01,m)-z[:,None])<.025
    inliers=match(design@params.T)
    support=inliers[:,inliers.sum(0).argmax()]
    for _ in range(2):
        if support.mean()<.75:
            return result
        coeff=np.linalg.lstsq(design[support],1/z[support],rcond=None)[0]
        support=match(design@coeff[:,None])[:,0]
    along_x=(x>=x0)&(x<x1)
    along_y=(y>=y0)&(y<y1)
    sides=[along_x&(y<y0),along_x&(y>=y1),along_y&(x<x0),along_y&(x>=x1)]
    if support.mean()<.75 or any((side&support).sum()<50 for side in sides):
        return result
    if 1/7.5<=coeff[2]<=5:
        result.update(status="planar_hypothesis",estimated_optical_z_m=round(float(1/coeff[2]),4),
                      surrounding_inlier_fraction=round(float(support.mean()),4))
    return result
