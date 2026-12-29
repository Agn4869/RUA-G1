"""G1 preview transforms in metres. Column-transform convention, arrays of row points."""
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


# Optical right/down/forward -> link forward/left/up.
OPTICAL = np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
URDF = Path(__file__).resolve().parents[1]/"assets/walk/g1_29dof_rev_1_0.urdf"


def transform(r,t):
    a=np.eye(4)
    a[:3,:3],a[:3,3]=r,t
    return a


def apply(t,points):
    return points@t[:3,:3].T+t[:3,3]


@lru_cache(maxsize=1)
def mounts():
    robot=ET.parse(URDF)
    def read(name):
        joint=robot.find(f"./joint[@name='{name}_joint']")
        if joint.get("type")!="fixed" or joint.find("parent").get("link")!="torso_link":
            raise ValueError("Unsupported G1 mounting model")
        origin=joint.find("origin")
        xyz,rpy=[np.fromstring(origin.get(k),sep=" ") for k in ("xyz","rpy")]
        return transform(Rotation.from_euler("xyz",rpy).as_matrix(),xyz)
    return read("d435")@transform(OPTICAL,np.zeros(3)),read("mid360")


def attitude(frame):
    """Estimate up from short low-dynamics accelerometer window. No yaw integration."""
    rows=np.asarray(frame.get("imu",[]),float)
    if rows.ndim!=2 or rows.shape[1]!=7 or len(rows)<8 or not np.isfinite(rows).all():
        return None
    time=frame.get("depth_stamp",frame.get("stamp"))
    if time is None or not np.isfinite(time):
        return None
    rows=rows[np.abs(rows[:,0]-time)<.086]
    if len(rows)<8 or abs(rows[:,0]-time).min()>.025 or (np.diff(rows[:,0])<=0).any():
        return None
    acc=rows[:,1:4]
    mean=acc.mean(0)
    norm=np.linalg.norm(mean)
    if (not .94<=norm<=1.06 or np.linalg.norm(acc.std(0))>.045
            or np.linalg.norm(rows[:,4:],axis=1).max()>.15):
        return None
    up=mounts()[1][:3,:3]@(mean/norm)
    if up[2]<.5:
        return None
    front=np.array([1.,0.,0.])-up*up[0]
    front/=np.linalg.norm(front)
    return np.stack([front,np.cross(up,front),up])


def coordinates(points,level):
    torso=apply(mounts()[0],points)
    return torso,torso@level.T if level is not None else None


def position_text(xyz):
    return "  ".join(f"{pos if v>=0 else neg} {abs(v):.2f}" for v,(pos,neg) in
                     zip(xyz,[("前","后"),("左","右"),("上","下")]))+" m"


@lru_cache(maxsize=1)
def rays():
    # Cylindrical azimuth/elevation display. Zero elevation is the horizon.
    az=np.deg2rad(np.linspace(65,-65,896,dtype=np.float32))
    el=np.deg2rad(np.linspace(4,-83,600,dtype=np.float32))[:,None]
    return np.stack((np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),
                     np.broadcast_to(np.sin(el),(600,896))),axis=-1)


def horizon(frame,bgr,level):
    if bgr is None or level is None:
        return None
    calib=frame.get("factory")
    if (not calib or bgr.shape[:2]!=(720,1280) or frame.get("source")!="unitree_videohub+native_depth"
            or abs(frame.get("rgb_stamp",-1)-frame.get("depth_stamp",1))>.085):
        return None
    r=np.asarray(calib["rotation"]).reshape(3,3,order="F")
    k=np.asarray(calib["rgb"])
    if (not np.isfinite(k).all() or not np.allclose(r.T@r,np.eye(3),atol=1e-4)
            or not np.isclose(np.linalg.det(r),1,atol=1e-4)):
        return None
    camera_to_level=level@mounts()[0][:3,:3]@r.T
    q=rays()@(camera_to_level@k.T).astype(np.float32)
    uv=q[:,:,:2]/np.maximum(q[:,:,2:],1e-5)
    img=cv2.remap(bgr,uv,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=(49,31,16))
    y=round(4/87*599)
    cv2.line(img,(0,y),(895,y),(187,181,86),1)
    for x in range(0,896,112):
        cv2.line(img,(x,y-3),(x,y+3),(187,181,86),1)
    cv2.putText(img,"0 deg",(12,y-7),cv2.FONT_HERSHEY_SIMPLEX,.45,(232,217,171),1,cv2.LINE_AA)
    return img


def point_at(g,uv,level):
    """Select a visible depth observation near an RGB pixel, excluding depth discontinuities."""
    if g is None or g.get("color") is None:
        return None
    valid=g["colored"]
    distance=np.linalg.norm(g["uv"][valid]-uv,axis=1)
    samples=g["xyz"][valid][distance<=10.]
    if len(samples)<4 or np.ptp(samples[:,2])>.10:
        return None
    return coordinates(np.median(samples,axis=0),level)
