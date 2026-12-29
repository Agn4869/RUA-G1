"""Optional G1 color recorder. No device, network, navigation or control calls."""
from collections import OrderedDict, Counter
import json
from pathlib import Path
import queue
import shutil
import threading

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from client.map_camera import decode, depth_image, geometry
from client.map_data import load
from client.map_level import mounts, transform
from client.map_products import write_ply


def moved(previous, row):
    if previous is None:
        return True
    a,b=Rotation.from_quat([previous[4:],row[4:]])
    return (np.linalg.norm(np.subtract(row[1:4],previous[1:4]))>=.15 or
            (a.inv()*b).magnitude()>=np.deg2rad(8)-1e-9)


def eligible(f):
    if (not f.get("laser_stamp") or not 0<=f.get("age",1)<.45 or
            not abs(f.get("laser_dt",1))<=.05 or not f.get("rgb_jpeg") or not f.get("mm")):
        return False
    t=f.get("depth_stamp")
    if t is None or not abs(f.get("rgb_stamp",f["stamp"])-t)<=.033:
        return False
    imu=np.asarray(f.get("imu",[]),float)
    if imu.ndim!=2 or imu.shape[1]!=7 or not np.isfinite(imu).all():
        return False
    imu=imu[np.abs(imu[:,0]-t)<.086]
    return (len(imu)>=8 and np.min(abs(imu[:,0]-t))<.025 and
            np.linalg.norm(imu[:,4:],axis=1).max()<1.0)


class Recorder:
    """Join asynchronous streams by exact MID-360 scan start, in either order."""
    def __init__(self,folder):
        self.folder=Path(folder)/"color_frames"
        self.frames=OrderedDict()
        self.poses=OrderedDict()
        self.last=None
        self.count=0
        self.stats=Counter()
        self.error=""
        self.events=queue.Queue(128)
        self.closed=threading.Event()
        self.worker=threading.Thread(target=self.run,daemon=True)
        self.worker.start()

    def submit(self,kind,value):
        if self.closed.is_set() or self.error:
            return
        try:
            self.events.put_nowait((kind,value))
        except queue.Full:
            self.stats["queue_full"]+=1

    def run(self):
        try:
            self.folder.mkdir()
            while not self.closed.is_set() or not self.events.empty():
                try:
                    kind,value=self.events.get(timeout=.1)
                except queue.Empty:
                    continue
                if kind=="frame":
                    if not eligible(value):
                        self.stats["timing_or_imu"]+=1
                        continue
                    stamp=value["laser_stamp"]
                    self.frames[stamp]=value
                else:
                    stamp,row=value
                    self.poses[stamp]=row
                if stamp in self.frames and stamp in self.poses:
                    self.accept(self.frames.pop(stamp),self.poses.pop(stamp))
                for pending,limit in ((self.frames,24),(self.poses,100)):
                    if len(pending)>limit:
                        pending.popitem(last=False)
                        if pending is self.frames:
                            self.stats["no_pose"]+=1
            self.stats["no_pose"]+=len(self.frames)
        except Exception as exc:
            self.error=str(exc)[:120]
        finally:
            self.frames.clear()
            self.poses.clear()

    def accept(self,f,row):
        if self.last is not None and row[0]<=self.last[0]:
            self.stats["old"]+=1
            return
        if not .05<row[0]-f["laser_stamp"]*1e-9<.16:
            self.stats["invalid_sweep"]+=1
            return
        if not moved(self.last,row):
            self.stats["stationary"]+=1
            return
        if self.count>=2000 or shutil.disk_usage(self.folder).free<2*1024**3:
            raise OSError("达到 2000 帧上限或磁盘余量不足 2 GB")
        if geometry(f,*decode(f))["color"] is None:
            self.stats["unregistered"]+=1
            return
        record=dict(frame=f,pose=list(row))
        dest=self.folder/f"{self.count:06d}.json"
        tmp=dest.with_suffix(".part")
        tmp.write_text(json.dumps(record,allow_nan=False,separators=(",",":")),encoding="utf8")
        tmp.replace(dest)
        self.count+=1
        self.last=list(row)

    def close(self):
        self.closed.set()
        self.worker.join()
        if self.folder.is_dir():
            report=dict(saved=self.count,rejected=dict(self.stats),error=self.error)
            with (self.folder/"manifest.json").open("x",encoding="utf8") as fp:
                json.dump(report,fp,ensure_ascii=False,indent=2)


def merge_voxels(old,points,rgb,index,size):
    # Keep the first observation so seeking never exposes future colors.
    new=np.column_stack((points,rgb,np.full(len(points),index))).astype(np.float32)
    data=np.vstack((old,new))
    while True:
        cells=np.floor(data[:,:3]/size).astype(np.int64)
        keys=(cells[:,0]*2097152+cells[:,1])*2097152+cells[:,2]
        idx=np.unique(keys,return_index=True)[1]
        data=data[np.sort(idx)]
        if len(data)<=450000:
            return data,size
        size*=1.5


def build(folder,output):
    """Regenerate a progressive archive from saved keyframes without a live session."""
    import yaml
    from client.map_offline import project
    folder,output=Path(folder),Path(output)
    rec=load(folder)
    params=yaml.safe_load((folder/"mapping.yaml").read_text())["/**"]["ros__parameters"]["extrin_calib"]
    imu_laser=transform(np.array(params["extrinsic_R"]).reshape(3,3),params["extrinsic_T"])
    camera,laser=mounts()
    imu_cam=imu_laser@np.linalg.inv(laser)@camera
    paint=np.zeros(len(rec.cloud),np.uint16)
    colors=np.full(rec.cloud.shape,[60,126,168],np.uint8)
    data=np.empty((0,7),np.float32)
    size=.015
    times=[]
    thumbs=[]
    rejected=[]
    last=-1.
    for path in sorted((folder/"color_frames").glob("[0-9]*.json")):
        try:
            item=json.loads(path.read_text(encoding="utf8"))
            row=np.array(item["pose"],float)
            f=item["frame"]
            i=np.searchsorted(rec.mapping[:,0],row[0])
            if (i>=len(rec.mapping) or not np.allclose(rec.mapping[i],row,atol=1e-6,rtol=0)
                    or row[0]<=last or not eligible(f) or not .05<row[0]-f["laser_stamp"]*1e-9<.16):
                raise ValueError("pose or timing")
            bgr,d=decode(f)
            g=geometry(f,bgr,d,step=1)
            if g["color"] is None:
                raise ValueError("color")
            world=transform(Rotation.from_quat(row[4:]).as_matrix(),row[1:4])
            ids,rgb,xyz,visual=project(rec.cloud,world@imu_cam,np.asarray(f["depth_K"]),g)
            if len(xyz)<100 or not len(ids):
                raise ValueError("overlap")
            preview=np.hstack([cv2.resize(im,(240,135),interpolation=cv2.INTER_AREA)
                               for im in (bgr,depth_image(d))])
            ok,jpg=cv2.imencode(".jpg",preview,[cv2.IMWRITE_JPEG_QUALITY,70])
            if not ok or jpg.size>48000:
                raise ValueError("thumbnail")
        except (ValueError,KeyError,TypeError,IndexError,cv2.error):
            rejected.append(path.name)
            continue
        last=row[0]
        times.append(float(last-rec.mapping[0,0]))
        thumbs.append(jpg.tobytes())
        unpainted=paint[ids]==0
        colors[ids[unpainted]]=rgb[unpainted]
        paint[ids[unpainted]]=len(times)
        data,size=merge_voxels(data,xyz,visual,len(times),size)
    if not times:
        raise ValueError("没有匹配的彩色关键帧，雷达地图保持原样")
    rec.visual=data[:,:3].copy()
    rec.colors=np.vstack((colors,data[:,3:6].astype(np.uint8)))
    rec.timeline=np.array(times)
    rec.thumbs=thumbs
    rec.observed=np.concatenate((paint,data[:,6].astype(np.uint16)))
    rec.fusion_time=times[0]
    output.mkdir(exist_ok=False)
    report=dict(accepted=len(times),skipped=rejected,voxel_m=size,visual=len(data),
                painted=int(np.count_nonzero(paint)),times_s=times,
                extrinsics="nominal URDF",sync="scan ID and arrival times, preview only")
    (output/"report.json").write_text(json.dumps(report,indent=2),encoding="utf8")
    write_ply(output/"G1_global.ply",np.vstack((rec.cloud,rec.visual)),rec.colors)
    tmp=output/"G1_replay.part"
    rec.save(tmp)
    load(tmp)
    tmp.replace(output/"G1_replay.zip")
    return report
