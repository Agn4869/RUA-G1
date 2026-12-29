"""Recover G1 maps archived with the MULTI_SCAN_FEAT exporter. Read-only input."""
from pathlib import Path
import json
import shutil
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from client.map_data import poses


def central_scan(path):
    # In this exporter the central scan retains time offsets (curvature).
    # Copies of neighbouring scans only carry XYZI, with zero curvature.
    with path.open("rb") as f:
        fields={}
        for _ in range(32):
            line=f.readline(4096).split()
            if line:
                fields[line[0]]=line[1:]
                if line[0]==b"DATA":
                    break
        if fields.get(b"DATA")!=[b"ascii"] or fields.get(b"FIELDS")!=b"x y z normal_x normal_y normal_z intensity curvature".split():
            raise ValueError("关键帧格式不匹配")
        rows=np.loadtxt(f,usecols=(0,1,2,7),ndmin=2)
    indices=np.flatnonzero(rows[:,3]>0)
    times=rows[indices,3]
    if (len(indices)<100 or np.any(np.diff(indices)!=1) or np.any(np.diff(times)<0)
            or not 50<times[-1]<151 or not np.isfinite(rows).all()):
        raise ValueError(f"无法分离中心帧 {path.name}")
    return rows[indices,:3]


def rebuild(folder,dest,leaf=.06):
    folder,dest=Path(folder),Path(dest)
    src=folder/"map"
    config=yaml.safe_load((folder/"mapping.yaml").read_text())["/**"]["ros__parameters"]["extrin_calib"]
    rot=np.asarray(config["extrinsic_R"]).reshape(3,3)
    offset=np.asarray(config["extrinsic_T"])
    transforms=np.loadtxt(src/"optimized_poses.txt",ndmin=2).reshape(-1,3,4)
    track=poses((folder/"lio.csv").read_bytes())
    scans=[]
    prev=-1
    for i,t in enumerate(transforms):
        j=np.argmin(np.linalg.norm(track[:,1:4]-t[:,3],axis=1))
        if (j<=prev or np.linalg.norm(track[j,1:4]-t[:,3])>.002 or
                np.linalg.norm(Rotation.from_quat(track[j,4:]).as_matrix()-t[:,:3])>.002):
            raise ValueError("关键帧与轨迹不一致")
        prev=j
        points=central_scan(src/"keyframe_cloud"/f"{i:06d}.pcd")
        scans.append((points@rot.T+offset)@t[:,:3].T+t[:,3])
    xyz=np.vstack(scans)
    cells=np.floor(xyz/leaf).astype(np.int64)
    keys=(cells[:,0]*2097152+cells[:,1])*2097152+cells[:,2]
    _,idx,n=np.unique(keys,return_inverse=True,return_counts=True)
    merged=np.column_stack([np.bincount(idx.ravel(),weights=x)/n for x in xyz.T])
    if len(merged)>500000:
        raise ValueError("请增加体素尺寸")
    dest.mkdir(parents=True,exist_ok=False)
    (dest/"map").mkdir()
    for name in ("lio.csv","mapping.yaml"):
        shutil.copyfile(folder/name,dest/name)
    count=len(merged)
    header=("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {count}\nHEIGHT 1\nPOINTS {count}\nDATA ascii")
    np.savetxt(dest/"map/cloudGlobal.pcd",merged,fmt="%.7g",header=header,comments="")
    report=dict(input=folder.name,frames=len(scans),observations=len(xyz),points=count,leaf_m=leaf)
    (dest/"rebuild.json").write_text(json.dumps(report,indent=2),encoding="utf8")
    return report
