import numpy as np
import pytest

from client.map_data import load, Recording
from client.map_offline import scan_pose, project
from client.map_camera import geometry


def test_g1_overlay_roundtrip(tmp_path):
    rows=np.array([[1.,0,0,0,0,0,0,1],[2.,0,0,0,0,0,0,1]])
    r=Recording("g1",np.zeros((1,3)),rows,np.empty((0,8)),np.ones((2,3)),
                np.ones((3,3),np.uint8),.5)
    r.save(tmp_path/"g1.zip")
    read=load(tmp_path/"g1.zip")
    assert read.fusion_time==.5 and read.indices(.4)==(1,0)
    np.testing.assert_array_equal(read.visual,r.visual)
    np.testing.assert_array_equal(read.colors,r.colors)
    assert len(read.cloud)==1
    r.fusion_time=2
    r.save(tmp_path/"bad.zip")
    with pytest.raises(ValueError):
        load(tmp_path/"bad.zip")


def test_scan_time_and_motion():
    rows=np.zeros((7,8))
    rows[:,0]=1+np.arange(7)*.1
    rows[:,-1]=1
    _,pose=scan_pose(rows,1200000000)
    np.testing.assert_allclose(pose,np.eye(4))
    with pytest.raises(ValueError):
        scan_pose(rows,1230000000)
    rows[4,1]=.03
    with pytest.raises(ValueError):
        scan_pose(rows,1200000000)


def test_project_rejects_occluded_points():
    k=np.array([[10,0,4],[0,10,4],[0,0,1]])
    f=dict(stamp=1.,depth_stamp=1.,clock="global",K=k,rectification="opencv_brown")
    g=geometry(f,np.full((9,9,3),[2,3,4],np.uint8),np.ones((9,9)),step=1)
    pts=np.array([[0,0,1],[0,0,1.03],[0,0,2],[0,0,-1],[3,0,1]])
    ids,rgb,_,_=project(pts,np.eye(4),k,g)
    assert ids.tolist()==[0] and rgb.tolist()==[[4,3,2]]
