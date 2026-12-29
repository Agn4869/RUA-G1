import base64
import json
import zlib

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import pytest

from client.map_continuous import Recorder,build,moved,eligible
from client.map_data import load
from client.map_level import mounts,apply


def frame(t):
    jpeg=cv2.imencode(".jpg",np.full((40,60,3),[38,104,203],np.uint8))[1]
    depth=np.full((40,60),1000,"<u2")
    return dict(laser_stamp=int(t*1e9),stamp=t,depth_stamp=t,rgb_stamp=t,laser_dt=.01,age=.03,
                depth_K=[[60,0,30],[0,60,20],[0,0,1]],clock="global",rectification="opencv_brown",
                imu=[[t+j*.005,0,0,-1,0,0,0] for j in range(-5,6)],
                shape=[40,60],rgb_jpeg=base64.b64encode(jpeg).decode(),
                mm=base64.b64encode(zlib.compress(depth)).decode())


def test_trigger():
    row=[1,0,0,0,0,0,0,1]
    assert not moved(row,[2,.149,0,0,0,0,0,1])
    assert moved(row,[2,.15,0,0,0,0,0,1])
    for deg,expected in [(7.9,False),(8,True),(90,True),(359,False)]:
        assert moved(row,[2,0,0,0,*Rotation.from_euler("z",deg,degrees=True).as_quat()])==expected
    f=frame(1)
    assert eligible(f)
    for change in [dict(age=1),dict(imu=[]),dict(laser_dt=.1),dict(rgb_stamp=1.05)]:
        assert not eligible(dict(f,**change))


def simulate(folder):
    rec=Recorder(folder)
    rows=[[.8,0,0,0,0,0,0,1]]
    centers=[]
    cam,lidar=mounts()
    for t,x in enumerate([0,.02,.18,.33,.35,.56],1):
        row=[t+.1,x,0,0,0,0,0,1]
        rows.append(row)
        centers.append(apply(np.linalg.inv(lidar)@cam,np.array([0,0,1]))+[x,0,0])
        events=[("frame",frame(t)),("pose",(t*10**9,row))]
        for event in events[::1 if t%2 else -1]:
            rec.submit(*event)
    rec.submit("frame",frame(8))
    rec.close()
    assert rec.count==4 and rec.stats["stationary"]==2 and rec.stats["no_pose"]==1
    np.savetxt(folder/"lio.csv",rows,delimiter=",")
    (folder/"map").mkdir()
    (folder/"map/cloudGlobal.pcd").write_text("FIELDS x y z\nPOINTS 6\nDATA ascii\n"+
        "".join(" ".join(map(str,p))+"\n" for p in centers))
    params=dict(extrinsic_R=np.eye(3).ravel().tolist(),extrinsic_T=[0,0,0])
    (folder/"mapping.yaml").write_text(json.dumps({"/**":{"ros__parameters":{"extrin_calib":params}}}))


def test_record_build_and_seek(tmp_path):
    simulate(tmp_path)
    dest=tmp_path/"color_map"
    report=build(tmp_path,dest)
    assert report["accepted"]==4
    r=load(dest/"G1_replay.zip")
    assert len(r.thumbs)==4 and len(r.cloud)==6
    assert len(r.visible(0)[0])==6
    assert np.all(r.visible(0)[1]==[60,126,168])
    assert len(r.visible(4)[0])>len(r.visible(1)[0])>6
    assert len(r.visible(0)[0])==6
    assert r.visible(4)[1][0,0]>190
    assert r.visible(1)[1][5,0]==60
    assert len(load(tmp_path).cloud)==6
    with pytest.raises(FileExistsError):
        build(tmp_path,dest)


def test_disk_guard(tmp_path,monkeypatch):
    from types import SimpleNamespace
    monkeypatch.setattr("client.map_continuous.shutil.disk_usage",lambda p:SimpleNamespace(free=100))
    rec=Recorder(tmp_path)
    rec.submit("pose",(10**9,[1.1,0,0,0,0,0,0,1]))
    rec.submit("frame",frame(1))
    rec.close()
    assert rec.error and not rec.count
