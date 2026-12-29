"""Read-only preview geometry. Never feeds SLAM, navigation or control."""
import base64
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
from client.map_level import mounts, apply, attitude


class Preview:
    """Bounded display cache. Retain the latest sample per 3 cm cell."""
    def __init__(self, limit=160000):
        self.limit=limit
        self.xyz=np.empty((0,3),np.float32)
        self.keys=np.empty(0,np.int64)

    def add(self, points):
        pts=points[np.isfinite(points).all(1)&(np.abs(points)<30000).all(1)]
        i,j,k=np.floor(pts/.03).astype(np.int64).T
        keys=(i*2097152+j)*2097152+k
        all_keys=np.concatenate((self.keys,keys))
        _,idx=np.unique(all_keys[::-1],return_index=True)
        take=len(all_keys)-1-np.sort(idx)[:self.limit][::-1]
        self.keys=all_keys[take]
        self.xyz=np.vstack((self.xyz,pts))[take]
        return self.xyz


def local_map(frame, history, cloud):
    """Invert the preview pose for this exact scan only. No wall-clock matching."""
    stamp=frame.get("laser_stamp")
    if not stamp or cloud is None:
        return None
    for start,row,offset in reversed(history):
        if start==stamp:
            return Rotation.from_quat(row[4:]).inv().apply(cloud-row[1:4])-offset
    return None


def fuse(frame, g, context=None):
    level=attitude(frame)
    if level is None:
        raise ValueError("等待静稳的 IMU 数据")
    if not 0<=frame.get("age",1)<.45 or not abs(frame.get("laser_dt",1))<=.05 or not frame.get("laser"):
        raise ValueError("等待与深度帧相差 50 ms 内的雷达")
    if g is None or g.get("color") is None or not g["colored"].any() or not abs(g["dt"])<=.033:
        raise ValueError("等待配对的彩色与深度帧")
    raw=np.frombuffer(base64.b64decode(frame["laser"],validate=True),"<f4").reshape(-1,3)
    if context is not None:
        raw=context
    raw=raw[np.isfinite(raw).all(1)&(np.linalg.norm(raw,axis=1)>.35)]
    if not len(raw):
        raise ValueError("等待有效雷达点")
    camera,lidar=mounts()
    torso=apply(lidar,raw)
    optical=apply(np.linalg.inv(camera),torso)
    # Compare against the visible surface at the same pixel on the sampled depth grid.
    k=np.asarray(frame.get("depth_K",frame.get("K")))
    ids=np.flatnonzero((optical[:,2]>.2)&(optical[:,2]<7.5))
    uvz=optical[ids]@k.T
    u,v=np.rint(uvz[:,:2]/uvz[:,2:]/g["step"]).astype(np.int64).T
    z=np.where(g["valid"],g["xyz"][:,:,2],0).astype(np.float32)
    h,w=z.shape
    inside=(u>0)&(v>0)&(u<w-1)&(v<h-1)
    u,v,ids=u[inside],v[inside],ids[inside]
    smooth=(cv2.dilate(z,None)-cv2.erode(z,None))<.12
    match=g["colored"][v,u]&smooth[v,u]&(np.abs(z[v,u]-optical[ids,2])<.04)
    rgb=np.full((len(raw),3),[72,157,209],np.uint8)
    rgb[ids[match]]=g["color"][v[match],u[match]]
    valid=g["colored"]
    visual=apply(camera,g["xyz"][valid])
    xyz=np.vstack((torso,visual))@level.T
    return xyz,np.vstack((rgb,g["color"][valid])),int(match.sum()),len(raw)
