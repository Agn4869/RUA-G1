"""Offline only. No connections to hardware or model endpoints."""
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import sys
from pathlib import Path
import pytest
import numpy as np

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root),str(root/"client"),str(root/"client/desk")]
import test_grasp_tools as fixtures
from agent.live_agent import decide_step, COORD_SCHEMA
from arm_hand import Coordination, sample
import hand_tools

text = "右手抓取篮子"

def test_point_measure_then_right_ik():
    scene,q = fixtures.PreviewTests().recorded_pose()
    from agent.rgbd import ORIGIN, OPTICAL
    scene.update(revo2=dict(side="right",phase="open",position=[0]*6),table_front_m=.6,
                 _measure=(np.full((20,20),.4),np.eye(3),ORIGIN,OPTICAL))
    def model(prompt,data,schema):
        if not data["measurements"]:
            return dict(tool="measure",points_uv=[[500,500]],hand_percent=0)
        goal = data["palm_mm"][1].copy()
        goal[2]+=20
        return dict(tool="move_palms_to",right_xyz_mm=goal,hand_percent=0)
    delta=decide_step(text,scene,q,model)["action"]["delta"]
    assert not any(delta["left"]) and any(delta["right"])


def test_router():
    assert hand_tools.infer(lambda *args:dict(route="coordinated",steps=[]),text)=="coordinated"

def decide(tool,phase,pct=0,mixed=False,held=False):
    scene,q = fixtures.PreviewTests().recorded_pose()
    if phase:
        scene.update(revo2=dict(side="right",phase=phase,position=[0]*6),table_front_m=.6)
    def model(prompt,data,schema):
        assert (schema is COORD_SCHEMA)==bool(phase)
        return dict(tool=tool,hand_percent=pct,plan_steps=["张手","接近","闭合"],current_step=1,
                    right_xyz_mm=[80,-200,50] if mixed else [])
    return decide_step(text,scene,q,model,q[12:] if held else None)

def test_planner():
    assert decide("hand_open","start")["side"]=="right"
    assert decide("hand_pre_grasp","open")["side"]=="right"
    assert decide("hand_close","approach",35,held=True)["percent"]==35

@pytest.mark.parametrize("args",[
    ("hand_open",None),("hand_open","start",0,True),("hand_close","open",30),
    ("hand_close","approach",30),("hand_close","approach",100,False,True),
    ("hand_close","approach",True,False,True),("walk","start"),("release","approach"),
    ("move_palms_to","open"),("move_palms_to","start")])
def test_reject(args):
    with pytest.raises(ValueError):decide(*args)

def rig():
    now=time.monotonic()
    sdk=NS(connection_epoch=1,frames=dict(right=[[0]*6 for i in range(4)]),comm_error="",last=now,
           remote_busy=False,busy=False,is_locked=lambda side:False,monitor=lambda:True,
           ros_mode="control",dispatch=Mock(),last_reason="",last_error="")
    p=NS(sdk_live=sdk,generation=1,online=True,cancel=NS(is_set=lambda:False),
         releasing=False,owner="hold",running=True,stable_hold=lambda:True,model_policy=True,
         pending=set(),pose_changed=lambda step:False,st=dict(arm_enabled=True,latched=False),
         finish_task=Mock(),next_observation=Mock())
    for dt in (1.2,.8,.4,0):
        p.last=now-dt
        sample(p,dict(q=[0]*29,rpy=[0]*3))
    c=Coordination(p,"right",.015)
    c.phase="approach"
    p.live_task=dict(coord=c,phase="thinking",trace=Mock())
    return p,sdk,c

def issue(p,s,c):
    from PyQt5.QtWidgets import QMessageBox
    with patch.object(QMessageBox,"question",return_value=QMessageBox.Yes):
        c.hand(p.live_task,(None,None,time.monotonic(),1,"hold"),
               dict(tool="hand_close",percent=35,side="right"))
    return s.dispatch.call_args.args

@pytest.mark.parametrize("fault",["cancel","lock","offline"])
def test_changes_during_confirmation(fault):
    from PyQt5.QtWidgets import QMessageBox
    p,s,c=rig()
    def ask(*args):
        if fault=="cancel":
            return QMessageBox.No
        if fault=="lock":
            p.st["latched"]=True
        if fault=="offline":
            s.connection_epoch+=1
        return QMessageBox.Yes
    with patch.object(QMessageBox,"question",side_effect=ask),pytest.raises(ValueError):
        c.hand(p.live_task,(None,None,time.monotonic(),1,"hold"),
               dict(tool="hand_close",percent=35,side="right"))
    s.dispatch.assert_not_called()


def test_hold_and_session():
    p,s,c=rig()
    cmd,d=issue(p,s,c)
    assert d.ready(s,cmd) and not d.ready(s,dict(cmd,side="left"))
    p.st["latched"]=True
    assert not d.ready(s)
    p.st["latched"]=False
    p.stable_hold=lambda:False
    assert not d.ready(s)
    p.stable_hold=lambda:True
    s.connection_epoch+=1
    assert not d.ready(s)
    p.live_task=None
    d.finish_live("已完成")
    p.finish_task.assert_not_called()

def test_attitude():
    p,s,c=rig()
    c.check()
    sample(p,dict(q=[0]*29,rpy=[0,np.radians(7.42),0]))
    with pytest.raises(ValueError,match="姿态"):c.check()

@pytest.mark.parametrize("position,message",[(350,"未验证抓稳"),(50,"中止")])
def test_no_auto_lift(position,message):
    p,s,c=rig()
    cmd,d=issue(p,s,c)
    s.frames["right"][0]=[position]*6
    d.finish_live("已完成")
    assert message in p.finish_task.call_args.args[0]
    p.next_observation.assert_not_called()
    s.dispatch.assert_called_once()
