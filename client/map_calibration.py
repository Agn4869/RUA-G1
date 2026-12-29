"""Stationary, read-only camera/LiDAR calibration candidate. Never changes deployment."""
import base64
from datetime import datetime
import json
from pathlib import Path
import threading

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from client.map_camera import frames,decode,geometry
from client.map_level import apply,attitude,mounts,transform


def sample(frame):
    level=attitude(frame)
    if level is None or "laser" not in frame or abs(frame["laser_dt"])>.065:
        return None
    _,d=decode(frame)
    g=geometry(frame,None,d,step=3)
    if not g:
        return None
    xyz=g["xyz"]
    points=xyz[1:-1,1:-1]
    neighbors=[xyz[2:,1:-1],xyz[:-2,1:-1],xyz[1:-1,2:],xyz[1:-1,:-2]]
    valid=g["valid"][1:-1,1:-1].copy()
    for view in neighbors:
        valid &= np.linalg.norm(view-points,axis=2)<.075
    normals=np.cross(neighbors[0]-neighbors[1],neighbors[2]-neighbors[3])
    lengths=np.linalg.norm(normals,axis=2)
    valid &= lengths>1e-7
    laser=np.frombuffer(base64.b64decode(frame["laser"],validate=True),"<f4").reshape(-1,3)
    laser=laser[(np.linalg.norm(laser,axis=1)>.35)&np.isfinite(laser).all(1)]
    if len(laser)<100 or valid.sum()<300:
        return None
    return dict(xyz=points[valid],normals=normals[valid]/lengths[valid,None],
                laser=laser,delay=frame["laser_dt"],level=level,
                stamp=frame["laser_stamp"],depth_stamp=frame["depth_stamp"])


def pairs(samples,t):
    rows=[]
    for s in samples:
        # t maps depth optical coordinates to raw livox_frame.
        q=apply(np.linalg.inv(t),s["laser"])
        dist,idx=s["tree"].query(q,distance_upper_bound=.06)
        mask=np.isfinite(dist)
        n=s["normals"][idx[mask]]@t[:3,:3].T
        p=apply(t,s["xyz"][idx[mask]])
        residual=np.sum((p-s["laser"][mask])*n,axis=1)
        rows.append(np.column_stack((np.cross(p,n),n,residual)))
    return np.vstack(rows)


def floor_check(points):
    """Local diagnostic, not an estimate of a robot's clearance."""
    lower=points[(points[:,2]<-.45)&(points[:,2]>-1.5)]
    if len(lower)<120:
        return None
    z,count=np.unique(np.rint(lower[:,2]/.04),return_counts=True)
    pts=lower[np.abs(lower[:,2]-.04*z[count.argmax()])<.055]
    for _ in range(3):
        if len(pts)<100 or np.linalg.svd(pts[:,:2]-pts[:,:2].mean(0),compute_uv=False)[-1]<.06*np.sqrt(len(pts)):
            return None
        a=np.c_[pts[:,:2],np.ones(len(pts))]
        fit=np.linalg.lstsq(a,pts[:,2],rcond=None)[0]
        pts=pts[np.abs(a@fit-pts[:,2])<.022]
    return dict(slope_deg=float(np.degrees(np.arctan(np.linalg.norm(fit[:2])))),
                z_intercept_m=float(fit[2]),points=len(pts))


def solve(samples):
    if len(samples)<6 or len({s["stamp"] for s in samples})!=len(samples):
        raise ValueError("需要至少六组不同的静止帧")
    if len({s["depth_stamp"] for s in samples})!=len(samples):
        raise ValueError("深度时间重复")
    if any(np.linalg.norm(s["level"]-samples[0]["level"])>.025 for s in samples):
        raise ValueError("采集期间姿态变化过大")
    for s in samples:
        s["tree"]=cKDTree(s["xyz"])
    cam,laser=mounts()
    seed=np.linalg.inv(laser)@cam
    t=seed.copy()
    train,test=samples[:-2],samples[-2:]
    for _ in range(10):
        rows=pairs(train,t)
        if len(rows)<100*len(train):
            raise ValueError("共同可见表面不足")
        j,res=rows[:,:6],rows[:,6]
        weight=1/np.sqrt(1+(res/.015)**2)
        mat=j*weight[:,None]
        sv=np.linalg.svd(mat,compute_uv=False)
        delta=np.linalg.lstsq(np.vstack((mat,np.diag([6,6,6,4,4,4]))),
                              np.r_[-res*weight,np.zeros(6)],rcond=None)[0]
        t=transform(Rotation.from_rotvec(delta[:3]).as_matrix(),delta[3:])@t
        if np.linalg.norm(delta)<1e-5:
            break
    def score(matrix):
        values=np.abs(pairs(test,matrix)[:,-1])
        if len(values)<200:
            raise ValueError("复核帧匹配不足")
        return dict(matches=len(values),median_mm=float(np.median(values)*1000),
                    p90_mm=float(np.percentile(values,90)*1000))
    before,after=score(seed),score(t)
    angle=float(np.rad2deg(Rotation.from_matrix(t[:3,:3]@seed[:3,:3].T).magnitude()))
    shift=float(np.linalg.norm(t[:3,3]-seed[:3,3]))
    issues=["仅单一静止场景，未完成多姿态验证","时间为主机到达时间，未验证硬件同步"]
    if sv[-1]<.04*sv[0]:
        issues.append("场景几何约束不足")
    if angle>4 or shift>.06:
        issues.append("相对模型变化过大")
    if (after["median_mm"]>=before["median_mm"] or after["p90_mm"]>before["p90_mm"]
            or after["matches"]<.9*before["matches"]):
        issues.append("复核残差或覆盖率未改善")
    def floor(s):
        return dict(lidar=floor_check(apply(laser,s["laser"])@s["level"].T),
                    camera=floor_check(apply(cam,s["xyz"])@s["level"].T))
    return dict(status="preview_only",applied=False,source="depth_optical",target="livox_frame",
                units="m",initial=seed.tolist(),candidate=t.tolist(),reasons=issues,
                rotation_change_deg=angle,translation_change_m=shift,condition=float(sv[0]/max(sv[-1],1e-12)),
                training_frames=len(train),holdout_frames=len(test),before=before,after=after,
                arrival_delta_ms=[round(s["delay"]*1000,3) for s in samples],
                floor_checks=[floor(s) for s in test])


def save(root,samples):
    report=solve(samples)
    dest=Path(root)/datetime.now().strftime("Calibration_%Y%m%d_%H%M%S_%f")
    dest.mkdir()
    (dest/"candidate.json").write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf8")
    for i,s in enumerate(samples):
        np.savez_compressed(dest/f"frame_{i}.npz",**{k:v for k,v in s.items() if k!="tree"})
    return dest,report


def collect(root,stop,progress):
    samples=[]
    timer=threading.Timer(24,stop.set)
    timer.daemon=True
    timer.start()
    try:
        for f in frames(stop,calibration=True):
            if not f:
                continue
            item=sample(f)
            if item and all(item["stamp"]!=s["stamp"] and item["depth_stamp"]!=s["depth_stamp"] for s in samples):
                samples.append(item)
                progress(len(samples))
            if len(samples)==8:
                break
        if stop.is_set() or len(samples)<8:
            raise ValueError("静止配对不足，请检查雷达、相机和 IMU")
        return save(root,samples)
    finally:
        timer.cancel()
        stop.set()
