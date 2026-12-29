"""Offline G1 fusion. Inputs are read only. Output goes to a new directory."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from client.map_camera import decode, geometry
from client.map_data import load
from client.map_level import apply, attitude, mounts, transform
from client.map_products import write_ply


def scan_pose(rows, stamp_ns):
    # G1 MID-360 stamp is start of a ~100 ms sweep, LIO records its end.
    # Accept only a static neighbourhood; archival frames lack per-point offsets.
    target=stamp_ns*1e-9+.1
    i=int(np.argmin(abs(rows[:,0]-target)))
    if i<2 or i+2>=len(rows) or abs(rows[i,0]-target)>.005:
        raise ValueError("没有对应的雷达位姿")
    window=rows[i-2:i+3]
    rotations=Rotation.from_quat(window[:,4:])
    if (np.max(np.diff(window[:,0]))>.15 or
            np.linalg.norm(window[:,1:4]-rows[i,1:4],axis=1).max()>.015 or
            (rotations[2].inv()*rotations).magnitude().max()>.015):
        raise ValueError("位姿不稳定")
    return rows[i],transform(rotations[2].as_matrix(),rows[i,1:4])


def project(cloud, world_camera, k, g):
    optical=apply(np.linalg.inv(world_camera),cloud)
    ids=np.flatnonzero((optical[:,2]>.2)&(optical[:,2]<7.5))
    uvz=optical[ids]@k.T
    u,v=np.rint(uvz[:,:2]/uvz[:,2:]).astype(int).T
    z=np.where(g["valid"],g["xyz"][:,:,2],0).astype(np.float32)
    h,w=z.shape
    inside=(u>0)&(v>0)&(u<w-1)&(v<h-1)
    u,v,ids=u[inside],v[inside],ids[inside]
    near=np.full_like(z,np.inf)
    np.minimum.at(near,(v,u),optical[ids,2])
    good=g["colored"]&((cv2.dilate(z,None)-cv2.erode(z,None))<.08)
    good[[0,-1],:]=False
    good[:,[0,-1]]=False
    ok=(good[v,u]&(np.abs(z[v,u]-optical[ids,2])<.04)
        &(optical[ids,2]<=near[v,u]+.02))
    return ids[ok],g["color"][v[ok],u[ok]],apply(world_camera,g["xyz"][good]),g["color"][good]


def build(folder, frames, output):
    rec=load(folder)
    params=yaml.safe_load((folder/"mapping.yaml").read_text())["/**"]["ros__parameters"]["extrin_calib"]
    imu_laser=transform(np.array(params["extrinsic_R"]).reshape(3,3),params["extrinsic_T"])
    camera,laser=mounts()
    imu_camera=imu_laser@np.linalg.inv(laser)@camera
    colors=np.zeros_like(rec.cloud,dtype=float)
    counts=np.zeros(len(colors),int)
    layers=[]
    times=[]
    skipped={}
    seen=set()
    for path in sorted(frames.glob("level*.json")):
        f=json.loads(path.read_text(encoding="utf-8-sig"))
        try:
            if not abs(f.get("laser_dt",1))<=.05 or attitude(f) is None:
                raise ValueError("缺少静稳 IMU 或雷达配对")
            stamp=f["laser_stamp"]
            if stamp in seen:
                raise ValueError("重复帧")
            row,world_imu=scan_pose(rec.mapping,stamp)
            g=geometry(f,*decode(f),step=1)
            if not g or g["color"] is None:
                raise ValueError("彩色与深度配对失败")
            ids,rgb,xyz,visual=project(rec.cloud,world_imu@imu_camera,np.asarray(f["depth_K"]),g)
            if not len(ids) or not len(xyz):
                raise ValueError("无共同可见点")
        except (ValueError,KeyError) as e:
            skipped[path.name]=str(e)
            continue
        seen.add(stamp)
        times.append(float(row[0]-rec.mapping[0,0]))
        colors[ids]+=rgb
        counts[ids]+=1
        layers.append(np.column_stack((xyz,visual)))
    if not layers:
        raise ValueError("无可用配对")
    # Average within 1 cm voxels in world coordinates. Never paint unseen surfaces.
    data=np.vstack(layers)
    _,index,n=np.unique(np.floor(data[:,:3]/.01).astype(int),axis=0,return_inverse=True,return_counts=True)
    voxel=np.column_stack([np.bincount(index.ravel(),weights=col)/n for col in data.T])
    mask=counts>0
    rgb=np.full(rec.cloud.shape,[60,126,168],np.uint8)
    rgb[mask]=np.rint(colors[mask]/counts[mask,None])
    rec.visual=voxel[:,:3].astype("<f4")
    rec.colors=np.vstack((rgb,np.rint(voxel[:,3:]).astype(np.uint8)))
    rec.fusion_time=max(times)
    report=dict(source=folder.name,times_s=sorted(times),skipped=skipped,
                lidar_points=len(mask),painted_lidar_points=int(mask.sum()),rgbd_voxels=len(voxel),
                frame="LIO world, metres",mount="nominal URDF",estimated_scan_duration_ms=100,
                mode="static preview, arrival-time paired, no hardware sync")
    output.mkdir(exist_ok=False,parents=True)
    rec.save(output/"G1_replay.zip")
    write_ply(output/"G1_global.ply",np.vstack((rec.cloud,rec.visual)),rec.colors)
    (output/"report.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf8")
    print(report)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ("folder","frames","output"):
        parser.add_argument(key,type=Path)
    args=parser.parse_args()
    build(args.folder,args.frames,args.output)
