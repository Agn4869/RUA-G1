"""Offline-only viewer checks, without starting SSH, WSL or the workbench."""
import base64
import tempfile
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest
from PyQt5.QtWidgets import QApplication

from client.map_data import Recording, heading, load, poses, snapshot
from client.map_page import MapPage
from client.map_ssh import stream_arguments


def recording():
    rows=np.array([[1.,0,0,0,0,0,0,1],[2.,1,0,0,0,0,0,1]])
    return Recording("fixture", np.array([[0.,0.,1.],[1.,2.,3.]]), rows, rows.copy())


def test_roundtrip_without_overwrite():
    with tempfile.TemporaryDirectory() as d:
        path=Path(d)/"sample.zip"
        data=recording()
        data.save(path)
        other=load(path)
        np.testing.assert_allclose(data.cloud,other.cloud)
        np.testing.assert_allclose(data.mapping,other.mapping)
        assert other.indices(.5)==(1,1)
        assert heading(other.mapping[0])==0
        with pytest.raises(FileExistsError):
            other.save(path)


def test_invalid_time():
    with pytest.raises(ValueError):
        poses(b"2,0,0,0,0,0,0,1\n1,0,0,0,0,0,0,1\n")


def test_snapshot_validation():
    xyz=np.array([[1.,2.,3.]],dtype="<f4")
    frame=dict(frame_id="livox_frame",point_count=1,xyz_f32le=base64.b64encode(xyz))
    np.testing.assert_allclose(snapshot(frame),xyz)
    for key,val in [("frame_id","map"),("point_count",2),("xyz_f32le","bad")]:
        with pytest.raises(ValueError):
            snapshot(dict(frame,**{key:val}))


def test_source_isolation():
    app=QApplication.instance() or QApplication([])
    w=MapPage(NS(pages=NS(currentIndex=lambda:0),real=NS()))
    w.finish(recording(),None)
    w.show()
    app.processEvents()
    w.toggle()
    w.source.setCurrentIndex(1)
    w.tick()
    assert not w.playing and not w.pending and w.scene.cloud is None
    w.source.setCurrentIndex(2)
    assert not w.session and w.scene.record is None
    w.source.setCurrentIndex(0)
    assert w.scene.record is w.data
    w.close()
    assert not w.timer.isActive()


def test_fixed_reader():
    args=stream_arguments()
    assert args[-2]=="G1" and "StrictHostKeyChecking=yes" in args
    cmd=args[-1]
    assert "--read-only" in cmd and "ChannelSubscriber" in cmd
    for forbidden in ("ChannelPublisher","--privileged","--device","--enable-","RUA_STEP_TOKEN"):
        assert forbidden not in cmd
