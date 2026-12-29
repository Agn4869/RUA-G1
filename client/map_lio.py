"""WSL-only FAST-LIVO2 input adapter. stdin is a read-only G1 sensor stream."""
import base64
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import zlib

import numpy as np
import rclpy
import yaml
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, PointCloud2, PointField
from nav_msgs.msg import Odometry
from fast_livo.srv import SaveMap


def send(**fields):
    print("MAP "+json.dumps(fields,allow_nan=False),flush=True)


def stamp(msg):
    t = msg.header.stamp
    return t.sec*10**9+t.nanosec


def header(msg, t):
    msg.header.frame_id = "livox_frame"
    msg.header.stamp.sec,msg.header.stamp.nanosec = divmod(t,10**9)


def scan(t, buf):
    a = np.frombuffer(zlib.decompress(base64.b64decode(buf,validate=True)),
                      dtype="f4,f4,f4,f4,u2,f4").copy()
    # Unitree PointCloud2 time spans ~100,000,000 at 10 Hz. The existing
    # PointXYZIRT input branch expects microseconds, internally converted to ms.
    offsets = a["f5"]
    if not (100 <= len(a) <= 40000 and np.isfinite(offsets).all()
            and offsets.min() >= 0 and 5e7 < offsets.max() < 1.5e8
            and (np.diff(offsets)>=0).all()):
        raise ValueError("invalid scan timing")
    offsets /= 1000
    msg=PointCloud2()
    header(msg,t)
    msg.height,msg.width=1,len(a)
    msg.point_step,msg.row_step=22,len(a)*22
    msg.fields=[PointField(name=n,offset=o,datatype=4 if n=="ring" else 7,count=1)
                for n,o in zip(["x","y","z","intensity","ring","time"],[0,4,8,12,16,18])]
    msg.data=a.tobytes()
    return msg


def main():
    root,data = Path(os.environ["ROOT"]),Path(os.environ["D"])
    profile = root/"loop.xml"
    if (os.environ.get("ROS_DOMAIN_ID")!="137" or
        os.environ.get("FASTDDS_DEFAULT_PROFILES_FILE")!=str(profile) or
        "<useBuiltinTransports>false" not in profile.read_text() or
        "<type>SHM</type>" not in profile.read_text()):
        raise RuntimeError("requires isolated ROS domain")
    out=data/time.strftime("G1_%Y%m%d_%H%M%S")
    out.mkdir()
    ns="/rua_replay/"
    cfg=yaml.safe_load((data/"office_map/mapping.yaml").read_text())
    p=cfg["/**"]["ros__parameters"]
    p["common"].update(map_save_path=str(out/"map")+"/",img_en=0,lidar_en=1,
                       lid_topic=ns+"livox/lidar",imu_topic=ns+"livox/imu")
    p["preprocess"].update(lidar_type=2,feature_extract_enabled=False,point_filter_num=1,blind=.35)
    p["wheel"]["enable_wheel_odom"]=False
    p["loop"]["loop_closure_enable_flag"]=False
    p["mapping"]["enable_gtsam"]=True
    extrinsic=np.array(p["extrin_calib"]["extrinsic_T"])
    conf=out/"mapping.yaml"
    conf.write_text(yaml.safe_dump(cfg))
    send(stage="初始化本机 ROS 2")
    rclpy.init(args=[])
    node=rclpy.create_node("g1_readonly_map",namespace=ns.rstrip("/"))
    lidar=node.create_publisher(PointCloud2,ns+"livox/lidar",20)
    imu=node.create_publisher(Imu,ns+"livox/imu",400)
    srv=node.create_client(SaveMap,ns+"fast_livo/save_map")
    poses,clouds={},{}
    scan_ends={}
    rows=[]
    def pair(t):
        if t in poses and t in clouds:
            row=poses.pop(t)
            cloud=clouds.pop(t)
            pts=Rotation.from_quat(row[4:]).apply(cloud+extrinsic)+row[1:4]
            start=next((s for s,end in scan_ends.items() if abs(end-t)<5000000),None)
            if not np.allclose(np.reshape(p["extrin_calib"]["extrinsic_R"],(3,3)),np.eye(3)):
                start=None
            send(pose=row,scan_start=start,offset=extrinsic.tolist(),cloud=base64.b64encode(pts.astype("<f4")).decode())
        for pending in (poses,clouds):
            while len(pending)>15:
                pending.pop(next(iter(pending)))
    def pose(m):
        v,q=m.pose.pose.position,m.pose.pose.orientation
        t=stamp(m)
        row=[t*1e-9,v.x,v.y,v.z,q.x,q.y,q.z,q.w]
        if not np.isfinite(row).all():
            raise ValueError("invalid pose")
        rows.append(row)
        poses[t]=row
        pair(t)
    def cloud(m):
        if not m.width or [f.offset for f in m.fields[:3]]!=[0,4,8]:
            return
        t=stamp(m)
        clouds[t]=np.ndarray((m.width,3),dtype="<f4",buffer=m.data,strides=(m.point_step,4)).copy()
        pair(t)
    node.create_subscription(Odometry,ns+"aft_mapped_to_init",pose,50)
    node.create_subscription(PointCloud2,ns+"undistort_cloud",cloud,20)
    def spin(sec):
        end=time.monotonic()+sec
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.004)
    spin(.6)
    if lidar.get_subscription_count() or imu.get_subscription_count() or srv.service_is_ready():
        raise RuntimeError("ROS domain occupied")
    cmd=[str(root/"fast/fastlivo_mapping"),"--ros-args","--params-file",str(conf),"-r","__ns:=/r",
         "-r","fast_livo/save_map:="+ns+"fast_livo/save_map"]
    for name in ("aft_mapped_to_init","undistort_cloud","path","tf","tf_static","cloud","robot_odom"):
        cmd+=["-r","/"+name+":="+ns+name]
    log=(out/"mapping.log").open("wb")
    send(stage="启动 FAST-LIVO2")
    env=os.environ.copy()
    # Isolate the thread-local point transform fix to this mapper process.
    fixed=root/"pointfix"
    if (fixed/"liblaser_mapping.so").is_file():
        env["LD_LIBRARY_PATH"]=str(fixed)+":"+env.get("LD_LIBRARY_PATH","")
    proc=subprocess.Popen(cmd,cwd=root/"runtime",stdin=subprocess.DEVNULL,stdout=log,stderr=log,env=env)
    saved=False
    issue=""
    n=ni=last=prev=0
    try:
        deadline=time.monotonic()+25
        while not (lidar.get_subscription_count()==imu.get_subscription_count()==1 and srv.service_is_ready()):
            spin(.05)
            if time.monotonic()>deadline or proc.poll() is not None:
                raise RuntimeError("mapper unavailable")
        send(ready=out.name)
        try:
            for line in sys.stdin.buffer:
                if not line.startswith(b"SCAN "):
                    continue
                t,samples,buf=json.loads(line[5:])
                if proc.poll() is not None or (prev and not 0<t-prev<500000000):
                    raise RuntimeError(f"lidar stream interrupted dt_ns={t-prev} code={proc.poll()}")
                prev=t
                for ts,*v in samples:
                    if last and -10000000 < ts-last <= 0:
                        continue
                    if (last and not 0<ts-last<100000000) or not np.isfinite(v).all():
                        raise ValueError("IMU timing")
                    last=ts
                    msg=Imu()
                    header(msg,ts)
                    msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z=v[:3]
                    msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=v[3:]
                    msg.orientation_covariance[0]=-1.
                    imu.publish(msg)
                    ni+=1
                if not last or abs(t-last)>500000000:
                    raise ValueError("cloud and IMU clocks")
                msg=scan(t,buf)
                scan_ends[t]=t+round(float(np.frombuffer(msg.data,"<f4",1,len(msg.data)-4)[0])*1000)
                if len(scan_ends)>40:
                    scan_ends.pop(next(iter(scan_ends)))
                lidar.publish(msg)
                n+=1
                if n%5==1:
                    send(scans=n,imu=ni,poses=len(rows))
                spin(.015)
        except (ValueError, RuntimeError, OSError, zlib.error) as error:
            issue=str(error)[:100]
        spin(1)
        if rows:
            req=srv.call_async(SaveMap.Request())
            deadline=time.monotonic()+120
            while not req.done() and time.monotonic()<deadline:
                spin(.05)
            saved=bool(req.done() and req.result().success)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(6)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        with (out/"lio.csv").open("w") as f:
            csv.writer(f).writerows(rows)
        metrics=dict(issue=issue,scans=n,imu=ni,poses=len(rows),exit=[proc.returncode],map_saved=saved)
        (out/"metrics.json").write_text(json.dumps(metrics))
        node.destroy_node()
        rclpy.try_shutdown()
        send(done=out.name,**metrics)


if __name__=="__main__":
    main()
