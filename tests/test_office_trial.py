"""Synthetic velocity lane, no DDS, SSH or production motion."""
import time
import math
import pytest
import numpy as np
from test_lab import body
from g1_control import IsolatedLoco
from client.nav_trial import parse, infer
from navigation.office_receiver import FakeLoco
from navigation.speed_calibration import analyze
from sim.walk import Gait


class OtherMode(FakeLoco):
    def GetFsmId(self):
        return 0,500


def stream(loco,**kw):
    now=time.monotonic()
    args=dict(body=body(now),arm_weight=0.,arm_busy=False,heartbeat=now,
              laser_stamp=now,clearance=1.,yaw_error=0.)
    args.update(kw)
    return loco.continuous(.2,0.,**args)


def test_watchdog_and_fsm():
    for driver in (FakeLoco,OtherMode):
        loco=IsolatedLoco(0,"offline",factory=driver)
        try:
            if driver==OtherMode:
                with pytest.raises(ValueError,match="WALK_FSM"):
                    stream(loco)
            else:
                for _ in range(4):
                    assert stream(loco)==(.2,0.)
                    time.sleep(.04)
                assert loco.cancelled.wait(.8)
                with pytest.raises(ValueError):
                    stream(loco)
        finally:
            loco.close()


@pytest.mark.parametrize("bad",[
    dict(arm_weight=None),dict(arm_weight=.001),dict(arm_busy=True),
    dict(laser_stamp=-1.),dict(heartbeat=-1.),dict(clearance=.33),
    dict(yaw_error=.21),dict(connected=False),dict(body=dict(body(0),rpy=[.3,0.,0.]))])
def test_guards(bad):
    loco=IsolatedLoco(0,"offline",factory=FakeLoco)
    try:
        assert stream(loco)==(.2,0.)
        with pytest.raises(ValueError):
            stream(loco,**bad)
        assert loco.cancelled.is_set()
    finally:
        loco.close()


def test_no_production():
    loco=object.__new__(IsolatedLoco)
    loco.offline=False
    with pytest.raises(ValueError,match="DISABLED"):
        stream(loco)


def test_agent():
    assert parse("前进1米")==dict(op="relative",x=1.)
    assert parse("改到 -1.45，3.15")==dict(op="go",x=-1.45,y=3.15)
    assert parse("马上停")["op"]=="stop"
    assert parse("前面有障碍吗")["op"]=="sense"
    state=dict(pose=[0.,0.,0.],goal=None,sectors={})
    expected=dict(op="relative",x=1.,y=0.,yaw=0.)
    assert infer(lambda *args:expected,"向前一米",state)==expected
    for bad in (dict(op="walk"),dict(x=math.nan),dict(x=5),dict(extra=True)):
        with pytest.raises(ValueError):
            infer(lambda *args:{**expected,**bad},"test",state)


def test_calibration():
    rows=[dict(trial=str(t),time_s=i*.1,cmd_mps=.18 if 6<=i<=18 else 0,
               measured_mps=.16 if 6<=i<=18 else .005,
               observed="moving" if 6<=i<=18 else "still")
          for t in range(3) for i in range(26)]
    assert analyze(rows[:26])["review_only_stop_mps"] is None
    assert analyze(rows)["lowest_repeatable_mps"]==.18
    assert .005<analyze(rows)["review_only_stop_mps"]<.16
    with pytest.raises(ValueError):
        analyze(rows[1:4]+rows[10:])


def test_standing_balance():
    g=Gait()
    for side in ("left","right"):
        q,j=map(np.array,zip(*g.standing_reach(side)))
        assert np.ptp(j[60:,g.names.index(side+"_shoulder_pitch_joint")])>.20
        assert np.max(np.linalg.norm(q[60:,:2]-q[60,:2],axis=1))<.05
        assert np.max(np.arccos(1-2*(q[:,4]**2+q[:,5]**2)))<.16
    with pytest.raises(ValueError):
        next(g.stream([(.2,0.,0.)],standing_arm=lambda *a:None))



class LostBrake(FakeLoco):
    def StopMove(self):
        # Deliberately lie about the ACK; observed speed must take precedence.
        return 0


def test_failed_stop_is_not_confirmed():
    loco=IsolatedLoco(0,"offline",factory=LostBrake)
    try:
        stream(loco)
        with pytest.raises(ValueError,match="WALK_STOP_FAILED"):
            loco.StopMove()
    finally:
        loco.close()
