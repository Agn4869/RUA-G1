"""Local visualization products. No goal publisher or controller dependencies."""
from pathlib import Path
import json
import numpy as np
import cv2


def occupancy(cloud, resolution=.10, floor=None):
    """Conservative floor evidence only. Unobserved cells remain unknown."""
    if cloud is None or len(cloud)<30 or not np.isfinite(cloud).all():
        raise ValueError("没有足够的地图点")
    if not .02 <= resolution <= .5:
        raise ValueError("栅格分辨率异常")
    xyz=np.asarray(cloud,float)
    if floor is None:
        lower=xyz[xyz[:,2] <= np.percentile(xyz[:,2],25),2]
        bins,counts=np.unique(np.rint(lower/.05),return_counts=True)
        if max(counts)<10:
            raise ValueError("地面证据不足")
        floor=float(bins[counts.argmax()]*.05)
    cells=np.floor(xyz[:,:2]/resolution).astype(np.int64)
    lo=cells.min(0)-3
    w,h=cells.max(0)-lo+4
    if max(w,h)>4096:
        raise ValueError("地图范围过大")
    x,y=(cells-lo).T
    z=xyz[:,2]-floor
    grid=np.full((h,w),205,np.uint8)
    free=np.abs(z)<.06
    hit=(z>=.08)&(z<=1.95)
    grid[h-1-y[free],x[free]]=254
    grid[h-1-y[hit],x[hit]]=0
    return grid,dict(image="map.pgm",mode="trinary",resolution=resolution,
                     origin=[float(lo[0]*resolution),float(lo[1]*resolution),0.0],
                     negate=0,occupied_thresh=.65,free_thresh=.196),floor


def save_grid(folder,grid,meta,floor):
    folder=Path(folder)
    folder.mkdir()
    h,w=grid.shape
    (folder/"map.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode()+grid.tobytes())
    header=f"# Inspection only. Estimated floor z={floor:.3f} m. No clearance validation.\n"
    (folder/"map.yaml").write_text(header+"".join(
        f"{key}: {value}\n" for key,value in meta.items()),encoding="ascii")


def semantic(g,objects):
    """Only per-frame optical coordinates, never global goals."""
    result=[]
    for obj in objects:
        label=dict(label=obj["label"],score=obj["score"],bbox=obj["bbox"])
        result.append(label)
        if not g or g["color"] is None or len(obj.get("polygon",[]))<3:
            continue
        mask=np.zeros((int(max(g["uv"][:,:,1][g["colored"]],default=0))+2,
                       int(max(g["uv"][:,:,0][g["colored"]],default=0))+2),np.uint8)
        cv2.fillPoly(mask,[np.asarray(obj["polygon"],np.int32)],1)
        mask=cv2.erode(mask,np.ones((5,5),np.uint8))
        u,v=np.rint(g["uv"][g["colored"]]).astype(int).T
        xyz=g["xyz"][g["colored"]][mask[v,u]>0]
        if len(xyz)<24:
            continue
        z=xyz[:,2]
        median=np.median(z)
        selected=xyz[np.abs(z-median)<max(.04,.06*median)]
        if len(selected)>=max(24,.6*len(z)):
            label["camera_xyz_m"]=np.median(selected,axis=0).round(3).tolist()
            label["samples"]=len(selected)
    return result


def mesh(g):
    if not g or g["color"] is None or not g["colored"].any():
        raise ValueError("缺少有效配对")
    ok=g["colored"]
    ids=np.zeros(ok.shape,np.int32)
    ids[ok]=np.arange(1,ok.sum()+1)
    a,b,c,d=ids[:-1,:-1],ids[:-1,1:],ids[1:,:-1],ids[1:,1:]
    faces=np.concatenate([np.stack((a,c,b),2),np.stack((b,c,d),2)]).reshape(-1,3)
    faces=faces[(faces>0).all(axis=1)]
    xyz=g["xyz"][ok]
    tri=xyz[faces-1]
    # Reject triangles crossing depth edges and missing measurements.
    edges=np.linalg.norm(tri-np.roll(tri,1,axis=1),axis=2)
    faces=faces[edges.max(1)<np.maximum(.035,tri[:,:,2].min(1)*.035)]
    if not len(faces):
        raise ValueError("没有连续表面")
    return xyz,g["color"][ok],g["uv"][ok],faces


def write_ply(path,xyz,rgb):
    with path.open("wb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\n"
                 f"element vertex {len(xyz)}\nproperty float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").encode())
        data=np.empty(len(xyz),[("xyz","<f4",3),("rgb","u1",3)])
        data["xyz"],data["rgb"]=xyz,rgb
        f.write(data.tobytes())


def export_model(folder,bgr,g,objects,frame):
    xyz,rgb,uv,faces=mesh(g)
    folder=Path(folder)
    folder.mkdir()
    h,w=bgr.shape[:2]
    (folder/"texture.png").write_bytes(cv2.imencode(".png",bgr)[1].tobytes())
    (folder/"surface.mtl").write_text("newmtl camera\nKd 1 1 1\nmap_Kd texture.png\n")
    with (folder/"surface.obj").open("w",encoding="ascii") as f:
        f.write("# Local optical coordinates, metres, single view\nmtllib surface.mtl\n")
        np.savetxt(f,xyz,fmt="v %.6f %.6f %.6f")
        np.savetxt(f,np.column_stack(((uv[:,0]+.5)/w,1-(uv[:,1]+.5)/h)),fmt="vt %.6f %.6f")
        f.write("usemtl camera\n")
        np.savetxt(f,np.repeat(faces,2,axis=1),fmt="f %d/%d %d/%d %d/%d")
    write_ply(folder/"cloud.ply",xyz,rgb)
    info=dict(frame="depth_optical",units="m",scope="single_view_preview",
              vertices=len(xyz),triangles=len(faces),timing=frame.get("clock"),
              projection=g["reason"],delta_ms=round(g["dt"]*1000,2),
              rgb_stamp=frame.get("rgb_stamp",frame["stamp"]),depth_stamp=frame["depth_stamp"],
              objects=semantic(g,objects))
    from client.map_level import attitude,coordinates,mounts
    level=attitude(frame)
    info["torso_from_depth_nominal"]=mounts()[0].tolist()
    info["level_from_torso_rotation"]=level.tolist() if level is not None else None
    for obj in info["objects"]:
        if "camera_xyz_m" in obj:
            torso,flat=coordinates(np.array(obj["camera_xyz_m"]),level)
            obj["torso_xyz_m"]=torso.round(3).tolist()
            if flat is not None:
                obj["level_xyz_m"]=flat.round(3).tolist()
    (folder/"observations.json").write_text(json.dumps(info,indent=2,ensure_ascii=False),encoding="utf8")
    return info

def validate_grid(path):
    """Check a new local export in a separate ROS domain, with no robot network."""
    import subprocess

    def linux(p):
        p=Path(p).resolve()
        if len(p.drive)!=2 or not p.drive[0].isalpha():
            raise ValueError("需要本地磁盘")
        return "/mnt/"+p.drive[0].lower()+p.as_posix()[2:]
    runner=Path(__file__).resolve().parents[1]/"navigation/map_validate.py"
    cmd=["wsl.exe","-d","Ubuntu-24.04","--exec","bash","-c",
         'set -eo pipefail; export ROOT=/var/tmp/rua-fast-6bdaeef D=/mnt/d/RUA-G1-offline-6bdaeef; '
         'cd /var/tmp/rua-fast-6bdaeef; source /opt/ros/jazzy/setup.bash; source ./env; '
         'export ROS_DOMAIN_ID=159; exec python3 -B "$1" "$2"',
         "map_validate",linux(runner),linux(path)]
    r=subprocess.run(cmd,capture_output=True,timeout=55,creationflags=subprocess.CREATE_NO_WINDOW)
    return r.returncode==0 and b"Verified " in r.stdout
