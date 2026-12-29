import base64
import numpy as np
import pytest
from client.map_fusion import Preview, local_map, fuse
from client.map_level import apply, mounts, attitude
from client.map_camera import geometry
from client.map_calibration import solve


def test_static_projection_and_gates():
    camera,lidar=mounts()
    up=lidar[:3,:3].T@np.array([0.,0.,1.])
    imu=[[1.+i*.005,*up,0,0,0] for i in range(-6,7)]
    points=apply(np.linalg.inv(lidar)@camera,np.array([[0.,0.,1.],[0.,0.,2.]]))
    f=dict(stamp=1.,depth_stamp=1.,age=.1,imu=imu,laser_dt=.01,
           laser=base64.b64encode(points.astype("<f4")),clock="global",
           K=[[10,0,6],[0,10,6],[0,0,1]],rectification="opencv_brown")
    np.testing.assert_allclose(attitude(f),np.eye(3),atol=1e-6)
    g=geometry(f,np.full((15,15,3),[4,5,6],np.uint8),np.ones((15,15)))
    xyz,rgb,n,total=fuse(f,g)
    assert n==1 and total==2
    np.testing.assert_array_equal(rgb[0],[6,5,4])
    np.testing.assert_array_equal(rgb[1],[72,157,209])
    np.testing.assert_allclose(xyz[0],apply(camera,np.array([0,0,1])),atol=1e-6)
    for overrides in [dict(age=.6),dict(laser_dt=.1),dict(depth_stamp=2.),
                      dict(imu=[r[:-1]+[.9] for r in imu])]:
        with pytest.raises(ValueError):
            fuse(dict(f,**overrides),g)


def test_same_scan_only():
    xyz=np.array([[2.,3.,4.]])
    history=[(101,[40.,1,2,3,0,0,0,1],[0.,0.,.1])]
    assert local_map(dict(laser_stamp=102),history,xyz) is None
    np.testing.assert_allclose(local_map(dict(laser_stamp=101),history,xyz),[[1,1,.9]])


def test_preview_limits_and_duplicate_calibration():
    cache=Preview(2)
    cache.add(np.array([[0.,0,0],[1.,1,1]]))
    np.testing.assert_allclose(cache.add(np.array([[1.01,1,1],[2,2,2],[np.nan,0,1]])),
                               [[1.01,1,1],[2,2,2]])
    with pytest.raises(ValueError):
        solve([dict(stamp=1)]*8)
