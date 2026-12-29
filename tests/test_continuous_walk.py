"""Simulation only. No network, SDK or hardware."""
import pytest
import numpy as np
from sim.continuous_walk import WalkTrial, ZERO
from sim.walk import Gait


@pytest.fixture(scope="module")
def gait():
    return Gait()


def tick(t,n=1,**overrides):
    for _ in range(n):
        t.tick(**dict(dict(fresh=True,clear=True),**overrides))


def test_one_goal(gait):
    t=WalkTrial(gait)
    t.request(dict(op="advance",id=1,meters=2))
    count=0
    for _ in range(700):
        tick(t)
        if t.state!="moving":
            break
        assert t.command[0]>0
        count+=1
    assert count>100 and t.state=="stopping"
    tick(t,210)
    assert t.state=="stopped" and t.reason=="arrived"
    assert np.hypot(t.forward-2,t.lateral)<.12
    with pytest.raises(ValueError):
        t.request(dict(op="advance",id=1,meters=2))


@pytest.mark.parametrize("reason",["cancelled","blocked","stale","released"])
def test_no_auto_resume(gait,reason):
    t=WalkTrial(gait)
    if reason=="released":
        t.begin("forward",1)
    else:
        t.request(dict(op="advance",id=1,meters=2))
    tick(t,80,held=True)
    assert t.command!=ZERO
    if reason=="cancelled":
        t.request(dict(op="cancel",id=1))
    tick(t,clear=reason!="blocked",fresh=reason!="stale")
    assert t.command==ZERO and t.state=="stopping"
    with pytest.raises(ValueError):
        t.request(dict(op="advance",id=2,meters=1))
    tick(t,220,held=True)
    assert t.command==ZERO and t.reason==reason and t.state=="stopped"


def test_legacy_pulse(gait):
    poses=list(gait.run((.20,0,0)))
    assert len(poses)==225
    assert len(list(gait.run((.20,0,0),stop=lambda:True)))==85
