"""Opt-in G1 viewer. Reuse the running bridge; never open a camera stream."""
import base64
import json
import os
from pathlib import Path
import shlex
import subprocess
import threading
import zlib
from client.map_ssh import READER

import cv2
import numpy as np

# Calibration queries enumerate existing profiles only. No pipeline, device reset or new driver.
# Only subscribe to existing DDS topics. No control channel or camera driver.
ATTITUDE = READER + r"""
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
imu_samples=deque(maxlen=240)
laser_samples=deque(maxlen=6)
def note_imu(m):
    a=m.linear_acceleration
    w=m.angular_velocity
    imu_samples.append((time.monotonic(),a.x,a.y,a.z,w.x,w.y,w.z))
imu=ChannelSubscriber("rt/utlidar/imu_livox_mid360",Imu_)
imu.Init(note_imu,16)
if calibration:
    laser=ChannelSubscriber(g1_lidar.TOPIC,PointCloud2_)
    laser.Init(lambda m:laser_samples.append((time.monotonic(),m)),2)
"""
REMOTE = r"""
import os,sys,time,json,base64,select,zlib,urllib.request,numpy as np

def factory():
    import pyrealsense2 as rs
    ctx=rs.context()
    devices=list(ctx.query_devices())
    if len(devices)!=1 or 'D435' not in devices[0].get_info(rs.camera_info.name):
        return None
    streams={}
    for sensor in devices[0].query_sensors():
        for p in sensor.get_stream_profiles():
            if not p.is_video_stream_profile() or p.fps()!=30: continue
            v=p.as_video_stream_profile()
            if (v.width(),v.height(),p.format()) in [(848,480,rs.format.z16),(1280,720,rs.format.rgb8)]:
                streams[p.stream_type()]=v
    d,c=streams[rs.stream.depth],streams[rs.stream.color]
    def k(v):
        i=v.get_intrinsics()
        if any(i.coeffs): raise ValueError()
        return [[i.fx,0,i.ppx],[0,i.fy,i.ppy],[0,0,1]]
    ex=d.get_extrinsics_to(c)
    return dict(depth=k(d),rgb=k(c),rotation=ex.rotation,translation=ex.translation)
try:
    calib=factory()
except Exception:
    calib=None
try:
    exec(attitude_code)
except Exception:
    imu_samples=laser_samples=()
req=urllib.request.Request("http://127.0.0.1:18839/frame",data=b"{}",
    headers={"Authorization":"Bearer "+os.environ["RUA_READ_TOKEN"],"Content-Type":"application/json"})
while not select.select([sys.stdin],[],[],.24)[0]:
    try:
        with urllib.request.urlopen(req,timeout=1.4) as resp:
            f=json.load(resp)
        row={k:f[k] for k in ("rgb_jpeg","stamp","rgb_stamp","depth_stamp","depth_raw",
            "shape","K","depth_K","clock","registered","source","rectification","coeffs") if k in f}
        row["factory"]=calib
        t=f.get("depth_stamp",f["stamp"])
        row["imu"]=[sample for sample in list(imu_samples) if abs(sample[0]-t)<.085]
        if calibration and laser_samples and "depth_stamp" in f:
            arrival,m=min(list(laser_samples),key=lambda s:abs(s[0]-t))
            if abs(arrival-t)<.065 and m.header.frame_id=="livox_frame":
                row["laser_dt"]=arrival-t
                row["laser_stamp"]=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
                row["laser"]=base64.b64encode(g1_lidar.unpack(m).tobytes()).decode()
        if "depth_f32le_m" in f:
            a=np.frombuffer(base64.b64decode(f["depth_f32le_m"]),"<f4")
            mm=np.where(np.isfinite(a)&(a>0)&(a<65),np.rint(a*1000),0).astype("<u2")
            row["mm"]=base64.b64encode(zlib.compress(mm.tobytes(),1)).decode()
        row["age"]=time.monotonic()-f["stamp"]
        print("FRAME "+json.dumps(row),flush=True)
    except Exception:
        print("FRAME {}",flush=True)
"""


def camera_args(calibration=False):
    reader=f"calibration={bool(calibration)}\nattitude_code={ATTITUDE!r}\n"+REMOTE
    ssh = Path(os.environ['SystemRoot'])/'System32/OpenSSH/ssh.exe'
    return [str(ssh),'-T','-o','BatchMode=yes','-o','ConnectTimeout=5',
            '-o','StrictHostKeyChecking=yes','-o','ForwardAgent=no',
            '-o','ClearAllForwardings=yes','-o','ServerAliveInterval=4',
            '-o','ServerAliveCountMax=2','G1',
            'docker exec -i rua-g1-lab /opt/rua/.venv-orin/bin/python -Bu -c '+shlex.quote(reader)]


def frames(stop,calibration=False):
    proc=subprocess.Popen(camera_args(calibration),stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                          stderr=subprocess.DEVNULL,creationflags=subprocess.CREATE_NO_WINDOW)
    def watch():
        stop.wait()
        proc.stdin.close()
        try:
            proc.wait(3)
        except subprocess.TimeoutExpired:
            proc.kill()
    threading.Thread(target=watch,daemon=True).start()
    try:
        for line in proc.stdout:
            if stop.is_set():
                break
            if line.startswith(b"FRAME "):
                yield json.loads(line[6:])
    finally:
        stop.set()


def decode(f):
    if not 0<=f.get("age",1)<.45:
        raise ValueError("相机数据过期")
    bgr=depth=None
    if f.get("rgb_jpeg"):
        bgr=cv2.imdecode(np.frombuffer(base64.b64decode(f["rgb_jpeg"],validate=True),np.uint8),1)
    if f.get("mm"):
        depth=np.frombuffer(zlib.decompress(base64.b64decode(f["mm"],validate=True)),"<u2").reshape(f["shape"])*.001
    return bgr,depth


def geometry(f,bgr,depth,step=3):
    """Unproject depth and sample available colors using a z buffer. Never infer a world pose."""
    if depth is None:
        return None
    h,w=depth.shape
    k=np.array(f.get("depth_K",f.get("K")),float)
    if k.shape!=(3,3) or not np.isfinite(k).all() or min(k[0,0],k[1,1])<=0:
        return None
    y,x=np.mgrid[:h:step,:w:step]
    z=depth[::step,::step]
    valid=np.isfinite(z)&(z>=.2)&(z<=7.5)
    xyz=np.stack(((x-k[0,2])*z/k[0,0],(y-k[1,2])*z/k[1,1],z),axis=-1)
    out=dict(step=step,xyz=xyz,valid=valid,uv=None,color=None,reason="仅深度几何",dt=None)
    if bgr is None:
        return out
    dt=abs(float(f.get("rgb_stamp",f["stamp"]))-float(f["depth_stamp"]))
    out["dt"]=dt
    if not dt<=.033:
        out["reason"]="两路时间差过大"
        return out
    calib=f.get("factory")
    if (f.get("registered") is False and f.get("clock")=="split" and calib
        and f.get("source")=="unitree_videohub+native_depth" and (h,w)==(480,848)
        and bgr.shape[:2]==(720,1280) and np.allclose(k,calib["depth"],atol=.01)):
        # librealsense stores rotation in column-major order.
        rot=np.array(calib["rotation"]).reshape((3,3),order="F")
        tr=np.array(calib["translation"])
        kc=np.array(calib["rgb"])
        if (not np.allclose(rot.T@rot,np.eye(3),atol=1e-4) or
                not np.isclose(np.linalg.det(rot),1,atol=1e-4) or not np.linalg.norm(tr)<.2
                or kc.shape!=(3,3) or not np.isfinite(kc).all() or min(kc[0,0],kc[1,1])<=0):
            return out
        projected=(xyz@rot.T+tr)@kc.T
        uv=projected[:,:,:2]/np.maximum(projected[:,:,2:],1e-6)
        out["reason"]="出厂投影估计 · 分路到达时间"
    elif (f.get("registered") is not False and f.get("clock")=="global" and
          f.get("rectification") in ("native","opencv_brown") and
          (f["rectification"]!="native" or not any(f.get("coeffs",[1]))) and bgr.shape[:2]==(h,w)):
        uv=np.stack((x,y),axis=-1)
        out["reason"]="已配准 RGB-D"
    else:
        return out
    u,v=np.rint(uv).astype(np.int32).transpose(2,0,1)
    inside=valid&(u>=0)&(u<bgr.shape[1])&(v>=0)&(v<bgr.shape[0])
    near=np.full(bgr.shape[:2],np.inf)
    np.minimum.at(near,(v[inside],u[inside]),z[inside])
    inside[inside]=z[inside]<=near[v[inside],u[inside]]+.04
    color=np.zeros(xyz.shape,np.uint8)
    color[inside]=bgr[v[inside],u[inside],::-1]
    out.update(uv=uv,color=color,colored=inside)
    return out


def depth_image(d):
    values=np.clip((5.-d)*255/4.8,0,255).astype(np.uint8)
    im=cv2.applyColorMap(values,cv2.COLORMAP_TURBO)
    im[(d<=0)|~np.isfinite(d)]=(36,26,18)
    return im
