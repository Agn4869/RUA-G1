"""Audit nominal extrinsics against paired stationary records. Never alter calibration."""
from pathlib import Path
import json
import numpy as np
from scipy.spatial import cKDTree
import yaml
from client.map_data import load
from client.map_level import apply, mounts, transform
from client.map_offline import scan_pose
from client.map_calibration import sample, pairs


def audit(folder,frames):
    data=load(folder)
    config=yaml.safe_load((folder/"mapping.yaml").read_text())["/**"]["ros__parameters"]["extrin_calib"]
    imu_laser=transform(np.asarray(config["extrinsic_R"]).reshape(3,3),config["extrinsic_T"])
    camera,laser=mounts()
    laser_camera=np.linalg.inv(laser)@camera
    for mat in (camera,laser,imu_laser):
        r=mat[:3,:3]
        if not np.allclose(r.T@r,np.eye(3),atol=1e-5) or abs(np.linalg.det(r)-1)>1e-5:
            raise ValueError("invalid rotation")
    tree=cKDTree(data.cloud)
    rows=[]
    for path in frames:
        frame=json.loads(path.read_text(encoding="utf-8-sig"))
        s=sample(frame)
        row=dict(frame=path.name)
        rows.append(row)
        if not s:
            row["reject"]="missing static sensor pair"
            continue
        q=apply(laser,s["laser"])
        x,y,z=q.T
        row["front_hits"]=int(((x>abs(y))&(np.hypot(x,y)<=3)&(np.hypot(x,y)>=.35)).sum())
        s["tree"]=cKDTree(s["xyz"])
        residual=pairs([s],laser_camera)
        row["pairs"]=len(residual)
        if len(residual):
            row["median_plane_mm"]=round(1000*float(np.median(abs(residual[:,-1]))),2)
        try:
            pose,world_imu=scan_pose(data.mapping,frame["laser_stamp"])
        except ValueError as exc:
            row["reject"]=str(exc)
            continue
        row["sweep_end_delta_ms"]=round(1000*(pose[0]-frame["laser_stamp"]*1e-9-.1),2)
        xyz=apply(world_imu@imu_laser,s["laser"])
        row["median_lidar_to_map_mm"]=round(float(np.median(tree.query(xyz)[0]))*1000,2)
    return dict(source=folder.name,axes="torso +X forward, +Y left, +Z up",frames=rows,
                torso_from_camera=camera.tolist(),torso_from_lidar=laser.tolist(),
                actual_navigation_authorized=False)


if __name__=="__main__":
    import sys
    print(json.dumps(audit(Path(sys.argv[1]),sorted(Path(sys.argv[2]).glob("level*.json"))),
                     ensure_ascii=False,indent=2))
