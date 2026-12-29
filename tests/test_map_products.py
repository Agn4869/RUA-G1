"""Offline geometry, artifact and gating checks. No devices or ROS."""
import numpy as np
import pytest
from client.map_camera import geometry
from client.map_products import export_model,mesh,occupancy,semantic,save_grid


def pair():
    rgb=np.zeros((36,48,3),np.uint8)
    rgb[:]=[42,68,166]
    depth=np.ones((36,48),float)
    depth[:,25:]=2.
    depth[:3]=0.
    frame=dict(registered=True,clock="global",rectification="native",coeffs=[0]*5,
               stamp=1.,depth_stamp=1.01,K=[[100.,0.,24],[0.,100.,18],[0.,0.,1]])
    return frame,rgb,depth


@pytest.mark.parametrize("key,value",[("depth_stamp",1.08),("registered",False),
                                      ("clock","split"),("coeffs",[1.])])
def test_no_unverified_colors(key,value):
    f,a,b=pair()
    f[key]=value
    g=geometry(f,a,b)
    assert g["color"] is None
    with pytest.raises(ValueError):
        mesh(g)


def test_mesh_and_labels(tmp_path):
    f,a,b=pair()
    g=geometry(f,a,b,1)
    xyz,rgb,uv,faces=mesh(g)
    assert (rgb==[166,68,42]).all()
    assert len(xyz)==33*48 and len(faces)>0
    assert np.ptp(xyz[faces-1,2],axis=1).max()==0
    det=dict(label="sample",bbox=[4,5,19,31],score=.81,polygon=[[4,5],[19,5],[19,31],[4,31]])
    assert semantic(g,[det])[0]["camera_xyz_m"][2]==1.
    dest=tmp_path/"output"
    info=export_model(dest,a,g,[det],f)
    assert info["vertices"]==len(xyz)
    assert (dest/"surface.obj").read_text().count("\nf ")==len(faces)
    assert (dest/"cloud.ply").read_bytes().startswith(b"ply\n")
    with pytest.raises(FileExistsError):
        export_model(dest,a,g,[det],f)


def test_split_factory_shapes():
    f,a,b=pair()
    f.update(registered=False,clock="split",source="unitree_videohub+native_depth",
             factory=dict(depth=f["K"],rgb=f["K"],rotation=np.eye(3).ravel(),translation=[0.,0.,0.]))
    assert geometry(f,a,b)["color"] is None
    a=np.zeros((720,1280,3),np.uint8)
    b=np.ones((480,848))
    assert geometry(f,a,b)["colored"].all()
    f["factory"]["translation"]=[1,0,0]
    assert geometry(f,a,b)["color"] is None


def test_occupancy_preserves_unknown_and_flips_y(tmp_path):
    xyz=np.array([[0,0,-1.3]]*36+[[0,1.,-1.3],[0,1.,-.8]])
    grid,m,floor=occupancy(xyz)
    assert np.isclose(floor,-1.3)
    assert grid[3,3]==0 and grid[-4,3]==254 and grid[4,3]==205
    assert np.allclose(m["origin"],[-.3,-.3,0])
    save_grid(tmp_path/"map",grid,m,floor)
    assert (tmp_path/"map/map.pgm").read_bytes().endswith(grid.tobytes())
    with pytest.raises(ValueError):
        occupancy(xyz[:10])
